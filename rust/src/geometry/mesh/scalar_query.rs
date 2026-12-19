//! Scalar Bullet contact generation for box and cylinder children.
use super::{mesh_pair, Aabb, CollisionMesh};
use crate::geometry::scalar::{Transform, V};
use crate::geometry::{
    CachedContact, ChildHistory, Contact, ContactManifold, ManifoldPoint, MeshContactOptions,
    TrianglePair,
};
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

    fn aabb(&self) -> Aabb {
        Aabb {
            min: self.min.widened(),
            max: self.max.widened(),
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

// Both Bullet constructors install the default margin, adjust it
// to the smallest dimension, then accept Chrono's full margin.
// Preserve each subtraction and restoration in scalar precision.
fn primitive_core(half: Vec3, envelope: f32, margin: f32) -> V {
    let outer = [half.x, half.y, half.z].map(|x| x as f32 + envelope);
    let safe = 0.1 * outer.into_iter().fold(f32::INFINITY, f32::min);
    let [x, y, z] = outer.map(|s| s - 0.04 + 0.04 - safe + safe - margin);
    V(x, y, z)
}

impl crate::geometry::Primitive {
    // cbtCylinderShape uses the same transformed box as cbtBoxShape,
    // including for rotations where the true cylinder bounds are tighter.
    pub(crate) fn scalar_proxy_bounds(
        self,
        frame: Frame,
        envelope: f32,
        rounding: f32,
    ) -> Option<Aabb> {
        let half = match self {
            Self::Cuboid(shape) => shape.lengths() * 0.5,
            Self::Cylinder(shape) => {
                Vec3::new(shape.radius(), shape.radius(), shape.height() * 0.5)
            }
            _ => return None,
        };
        let margin = envelope + rounding;
        let outer = primitive_core(half, envelope, margin) + V(margin, margin, margin);
        let bounds = Bounds::primitive(&Transform::new(frame)?, outer).aabb();
        (bounds.min.is_finite() && bounds.max.is_finite()).then_some(bounds)
    }
}

impl CollisionMesh {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn scalar_query(
        &self,
        mesh_frame: Frame,
        primitive_frame: Frame,
        half: Vec3,
        cylinder: bool,
        options: MeshContactOptions,
        remaining: &mut usize,
        history: Option<(&mut ChildHistory, &mut Vec<u64>)>,
    ) -> Option<Vec<Contact>> {
        if self.faces().is_empty() {
            if let Some((history, _)) = history {
                *history = ChildHistory::default();
            }
            return Some(Vec::new());
        }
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

        let core = primitive_core(half, ep, primitive_margin);
        let half = core.widened();
        // cbtCompoundCollisionAlgorithm first queries the local child tree,
        // then tests each candidate in world space. Single faces dispatch
        // directly to the convex solver and do not use either child test.
        let compound = if self.faces().len() > 1 {
            let mesh = Transform::new(mesh_frame)?;
            let primitive = Transform::new(primitive_frame)?;
            let outer = core + V(primitive_margin, primitive_margin, primitive_margin);
            let local = Bounds::primitive(&mesh.inverse_product(&primitive), outer);
            let world = Bounds::primitive(&primitive, outer);
            Some((mesh, local, world))
        } else {
            None
        };
        let pair_for = |face: [usize; 3]| TrianglePair {
            triangle: face.map(|i| self.vertices()[i]),
            mesh_frame,
            primitive_frame,
            half,
            cylinder,
            mesh_first,
            mesh_margin: mesh_margin.into(),
            primitive_margin: primitive_margin.into(),
        };
        // Keep rejecting invalid scalar triangles even if the tree would
        // prune their entire branch before reaching narrow phase.
        if !self
            .faces()
            .iter()
            .all(|&face| pair_for(face).valid(threshold))
        {
            return None;
        }
        let (history, mut reported) = history.unzip();
        let previous = history.as_ref().map_or(&[][..], |h| h.single.as_slice());
        let slots = if let Some((mesh, local, world)) = &compound {
            let ids = if self.faces().len() == 2 {
                // A two-leaf DBVT visits the second child first (LIFO).
                [1, 0]
                    .into_iter()
                    .filter(|&id| {
                        let triangle = self.faces()[id].map(|i| V::narrow(self.vertices()[i]));
                        local.overlaps_triangle(triangle, em, sweep)
                            && world.overlaps_triangle(triangle.map(|v| mesh.apply(v)), em, sweep)
                    })
                    .collect()
            } else {
                mesh_pair::query_bounds(
                    self,
                    [em, sweep],
                    mesh,
                    local.aabb(),
                    world.aabb(),
                    remaining,
                )?
            };
            if previous.is_empty() {
                ids.into_iter().map(|id| (id, None)).collect()
            } else {
                mesh_pair::slots_for_bounds(
                    self,
                    [em, sweep],
                    mesh,
                    world.aabb(),
                    ids,
                    previous,
                    remaining,
                )?
            }
        } else {
            vec![(0, None)]
        };
        let mut next = ChildHistory::default();
        let mut contacts = Vec::new();
        for (id, old) in slots {
            // Chrono clears triangle/convex contacts on each visit. Only
            // children skipped by the local tree can reuse old witnesses.
            let mut manifold = if let Some(index) = old {
                previous[index].1.clone()
            } else {
                let pair = pair_for(self.faces()[id]);
                if let Some(hit) = pair.scalar_contact(threshold) {
                    let point =
                        ManifoldPoint::from_world(a, b, hit.point_a, hit.point_b, hit.normal_on_b)?;
                    ContactManifold::from_points(&[CachedContact {
                        point,
                        distance: hit.distance,
                    }])?
                } else {
                    ContactManifold::default()
                }
            };
            for (normal_on_b, refreshed) in manifold.report_pair(a, b, threshold, report_margin)? {
                // The solver always receives mesh first. Undo only the collision
                // envelopes, retaining the physical sweep and rounded corners.
                let (p, q, n) = if mesh_first {
                    (refreshed.point_a, refreshed.point_b, -normal_on_b)
                } else {
                    (refreshed.point_b, refreshed.point_a, normal_on_b)
                };
                // ChCollisionSystemBullet uses ChVector3::Normalize before envelope removal.
                let normal = n * n.norm_squared().sqrt().recip();
                // Empty or unreported slots have no solver row. Record the
                // emitting face before the global dispatcher sorts the hits.
                if let Some(ids) = &mut reported {
                    ids.push(id as u64);
                }
                contacts.push(Contact {
                    normal,
                    point_a: p - normal * f64::from(em),
                    point_b: q + normal * f64::from(ep),
                    depth: refreshed.distance + f64::from(em) + f64::from(ep),
                    effective_radius: 0.1,
                });
            }
            if history.is_some() && compound.is_some() {
                next.single.push((id, manifold));
            }
        }
        if let Some(history) = history {
            *history = next;
        }
        Some(contacts)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    #[test]
    fn scalar_box_follows_square_fan_tree_order() {
        use crate::surface::TriangleMesh;
        let center = Vec3::new(0.5, 0.5, 0.);
        let query = |mesh: &CollisionMesh, remaining: &mut usize| {
            mesh.scalar_query(
                Frame::IDENTITY,
                Frame::new(
                    center + (0.1875 + 1. / 32. - 1. / 512.) * Vec3::Z,
                    Quat::IDENTITY,
                ),
                Vec3::new(0.25, 0.125, 0.1875),
                false,
                MeshContactOptions {
                    sweep: 0.03125,
                    mesh_first: Some(false),
                    ..Default::default()
                },
                remaining,
                None,
            )
        };
        let (x, y) = (Vec3::X, Vec3::Y);
        let directions = [-y, x, y, -x];
        // Moving the fan center slightly changes which branch owns face 1.
        for (offset, order) in [(0., [3, 2, 1, 0]), (1. / 32., [1, 3, 2, 0])] {
            let vertices = vec![Vec3::ZERO, x, y, x + y, center + offset * x];
            let faces = vec![[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]];
            let mut mesh = CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap();
            let hits = query(&mesh, &mut 100).unwrap();
            assert_eq!(hits.len(), 4);
            for (hit, id) in hits.iter().zip(order) {
                assert!((hit.point_a - center).dot(directions[id]) > 0.);
            }
            let mut budget = 1;
            assert!(query(&mesh, &mut budget).is_none());
            assert_eq!(budget, 0);
            // Exercise the defensive guard even though surface import rejects empty meshes.
            std::sync::Arc::get_mut(&mut mesh.0).unwrap().faces.clear();
            assert!(query(&mesh, &mut budget).unwrap().is_empty());
        }
    }

    #[test]
    fn skipped_compound_child_refreshes_until_world_separation() {
        // A tilted sheet permits a gap along its normal while its world
        // bounds still overlap the primitive. The far child never runs.
        let mesh = CollisionMesh::new(
            crate::surface::TriangleMesh::new(
                vec![
                    Vec3::new(-2., -2., 0.),
                    Vec3::new(2., -2., 0.),
                    4. * Vec3::Y,
                    10. * Vec3::X,
                    11. * Vec3::X,
                    10. * Vec3::X + Vec3::Y,
                ],
                vec![[0, 1, 2], [3, 4, 5]],
            )
            .unwrap(),
        )
        .unwrap();
        let rotation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_4);
        for cylinder in [false, true] {
            let query = |height: f64, history: &mut ChildHistory, budget: &mut usize| {
                mesh.scalar_query(
                    Frame::new(Vec3::ZERO, rotation),
                    Frame::new(rotation.rotate(height * Vec3::Z), rotation),
                    Vec3::new(0.25, 0.25, 0.25),
                    cylinder,
                    MeshContactOptions {
                        sweep: 0.0625,
                        rounding: 0.0625,
                        mesh_first: Some(false),
                        ..Default::default()
                    },
                    budget,
                    Some((history, &mut Vec::new())),
                )
            };
            let mut history = ChildHistory::default();
            let first = query(0.30, &mut history, &mut 100).unwrap();
            assert_eq!(first.len(), 1);
            assert!(first[0].depth < 0.);
            let saved = history.clone();
            // A second, still valid contact would survive a normal update.
            // Chrono clears all old points before processing a visited face.
            let mut extra = history.single[0].1.points()[0];
            extra.point.local_a += Vec3::X * 0.125;
            extra.point.local_b += Vec3::X * 0.125;
            history.single[0].1.insert(extra, 0.).unwrap();
            assert_eq!(query(0.30, &mut history, &mut 100).unwrap(), first);
            assert_eq!(history, saved);
            assert!(query(0.32, &mut history, &mut 0).is_none());
            assert_eq!(history, saved);

            // A cold query at the same pose misses the child entirely.
            let mut cold = ChildHistory::default();
            assert!(query(0.32, &mut cold, &mut 100).unwrap().is_empty());
            assert!(cold.single.is_empty());
            let retained = query(0.32, &mut history, &mut 100).unwrap();
            assert_eq!(retained.len(), 1);
            assert!((retained[0].depth - first[0].depth - 0.02).abs() < 1e-5);
            assert_eq!(
                history.single[0].1.points()[0].point,
                saved.single[0].1.points()[0].point
            );

            // Moving beyond the threshold drops the point but keeps the slot.
            assert!(query(0.4, &mut history, &mut 100).unwrap().is_empty());
            assert_eq!(history.single, [(0, ContactManifold::default())]);
            assert!(query(8., &mut history, &mut 100).unwrap().is_empty());
            assert!(history.single.is_empty());
        }
    }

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
