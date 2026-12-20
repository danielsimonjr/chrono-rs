//! Two-leaf compound tree culling in the first body's local frame.
use super::{child_bounds, Aabb, CollisionMesh, Frame, Transform, V};

// cbtTransformAabb(min, max, 0, transform, ...). The center and
// half-extents must be rounded separately, even for axis-aligned boxes.
pub(super) fn transformed(bounds: Aabb, transform: &Transform) -> Option<Aabb> {
    transformed_with_margin(bounds, transform, 0.)
}

pub(super) fn transformed_with_margin(
    bounds: Aabb,
    transform: &Transform,
    margin: f32,
) -> Option<Aabb> {
    let min = V::narrow(bounds.min);
    let max = V::narrow(bounds.max);
    let half = (max - min) * 0.5 + V(margin, margin, margin);
    let center = transform.apply((max + min) * 0.5);
    let [x, y, z] = transform
        .rows
        .map(|V(a, b, c)| half.dot(V(a.abs(), b.abs(), c.abs())));
    let extent = V(x, y, z);
    let min = (center - extent).widened();
    let max = (center + extent).widened();
    (min.is_finite() && max.is_finite()).then_some(Aabb { min, max })
}

pub(super) fn intersects(a: Aabb, b: Aabb) -> bool {
    a.min.x <= b.max.x
        && a.max.x >= b.min.x
        && a.min.y <= b.max.y
        && a.max.y >= b.min.y
        && a.min.z <= b.max.z
        && a.max.z >= b.min.z
}

// MycollideTT tests the merged local root first. A leaf missed here
// never enters Process, even when its world-space bounds overlap.
pub(super) fn overlaps(
    a: &CollisionMesh,
    b: &CollisionMesh,
    frames: [Frame; 2],
    margins: [[f32; 2]; 2],
) -> Option<[bool; 4]> {
    let relative = Transform::new(frames[0])?.inverse_product(&Transform::new(frames[1])?);
    let first = child_bounds(a, Frame::IDENTITY, margins[0])?;
    let second = child_bounds(b, Frame::IDENTITY, margins[1])?;
    let root = transformed(second[0].union(second[1]), &relative)?;
    if !intersects(first[0].union(first[1]), root) {
        return Some([false; 4]);
    }
    let children = [
        transformed(second[0], &relative)?,
        transformed(second[1], &relative)?,
    ];
    Some(std::array::from_fn(|id| {
        intersects(first[id / 2], children[id % 2])
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        math::{Quat, Vec3},
        surface::TriangleMesh,
    };

    #[test]
    fn leaf_bits_follow_first_then_second_index() {
        let offset = Vec3::X * 3.;
        let mesh = CollisionMesh::new(
            TriangleMesh::new(
                vec![
                    Vec3::ZERO,
                    Vec3::X,
                    Vec3::Y,
                    offset,
                    offset + Vec3::X,
                    offset + Vec3::Y,
                ],
                vec![[0, 1, 2], [3, 4, 5]],
            )
            .unwrap(),
        )
        .unwrap();
        let pose = Frame::new(offset, Quat::IDENTITY);
        let margins = [[0., 0.]; 2];
        assert_eq!(
            overlaps(&mesh, &mesh, [Frame::IDENTITY, pose], margins),
            Some([false, false, true, false])
        );
        assert_eq!(
            overlaps(&mesh, &mesh, [pose, Frame::IDENTITY], margins),
            Some([false, true, false, false])
        );
    }

    #[test]
    fn tilted_plate_root_rounding_depends_on_body_order() {
        let plate = CollisionMesh::new(
            TriangleMesh::new(
                vec![
                    Vec3::new(-0.25, -0.125, 0.),
                    Vec3::new(-0.25, 0.125, 0.),
                    Vec3::new(0.25, 0.125, 0.),
                    Vec3::new(0.25, -0.125, 0.),
                ],
                vec![[0, 1, 2], [0, 2, 3]],
            )
            .unwrap(),
        )
        .unwrap();
        let floor = CollisionMesh::new(
            TriangleMesh::new(
                vec![
                    Vec3::ZERO,
                    Vec3::X * 2.,
                    Vec3::Y * 2.,
                    (Vec3::X + Vec3::Y) * 2.,
                ],
                vec![[0, 1, 2], [1, 3, 2]],
            )
            .unwrap(),
        )
        .unwrap();
        // A plate dropping at dt=1/256 s reaches this pose just before step 198.
        let pose = Frame::new(
            Vec3::new(1.068359375, 1., 0.06250000186265332),
            Quat::new(1., 0., 1.7562492406680364e-9, 0.),
        );
        let margins = [[0., 1. / 32.]; 2];
        assert_eq!(
            overlaps(&plate, &floor, [pose, Frame::IDENTITY], margins),
            Some([false; 4])
        );
        assert_eq!(
            overlaps(&floor, &plate, [Frame::IDENTITY, pose], margins),
            Some([true; 4])
        );
        let level = Frame::new(pose.position, Quat::IDENTITY);
        assert_eq!(
            overlaps(&plate, &floor, [level, Frame::IDENTITY], margins),
            Some([true; 4])
        );
    }
}
