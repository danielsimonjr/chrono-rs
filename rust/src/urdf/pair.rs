//! Narrow-phase queries between URDF collision primitives.
use super::{Result, Shape};
use crate::{
    geometry::{Contact, Cuboid, Cylinder, Primitive, Sphere},
    math::Frame,
};

fn primitive(shape: &Shape) -> Result<Primitive> {
    match *shape {
        Shape::Sphere { radius } => Sphere::new(radius).map(Primitive::Sphere),
        Shape::Box { size } => Cuboid::new(size).map(Primitive::Cuboid),
        Shape::Cylinder { radius, length } => {
            Cylinder::new(radius, length).map(Primitive::Cylinder)
        }
        Shape::Mesh { .. } | Shape::Unsupported => {
            return Err("URDF pair contacts require primitive shapes".into());
        }
    }
    .ok_or_else(|| "invalid URDF collision dimensions".into())
}

pub(super) fn contacts(a: &Shape, fa: Frame, b: &Shape, fb: Frame) -> Result<Vec<Contact>> {
    let mut hits = Vec::new();
    let (first, second) = (primitive(a)?, primitive(b)?);
    // Self-contact visits user-selected link pairs without a rigid-body
    // sweep. Cull distant shapes before running a convex query.
    if first.bounds(fa).overlaps(second.bounds(fb)) {
        first.contacts(fa, second, fb, &mut |contact| hits.push(contact));
    }
    Ok(hits)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{Quat, Vec3};

    const SPHERE: Shape = Shape::Sphere { radius: 1. };
    const BOX: Shape = Shape::Box {
        size: Vec3::new(2., 2., 2.),
    };
    const CYL: Shape = Shape::Cylinder {
        radius: 1.,
        length: 4.,
    };

    #[test]
    fn pair_order_sets_witness_points_and_normals() {
        let shapes = [BOX, SPHERE, CYL];
        for a in &shapes {
            for b in &shapes {
                let hits = contacts(
                    a,
                    Frame::IDENTITY,
                    b,
                    Frame::new(Vec3::X * 1.75, Quat::IDENTITY),
                )
                .unwrap();
                assert!(!hits.is_empty(), "{a:?}, {b:?}");
                for hit in hits {
                    assert_eq!(hit.normal, Vec3::X);
                    assert_eq!(hit.point_a.x, 1.);
                    assert_eq!(hit.point_b.x, 0.75);
                    assert_eq!(hit.depth, -0.25);
                }
            }
        }
    }

    #[test]
    fn rotated_cylinder_and_box_contact_at_the_axial_tip() {
        let rotation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
        let tube = Frame::new(Vec3::ZERO, rotation);
        let block = Shape::Box {
            size: Vec3::new(2., 2., 1.),
        };
        let pose = Frame::new(Vec3::X * 2.25, rotation);
        let forward = contacts(&CYL, tube, &block, pose).unwrap();
        let reverse = contacts(&block, pose, &CYL, tube).unwrap();
        assert!(!forward.is_empty());
        assert_eq!(forward.len(), reverse.len());
        for (a, b) in forward.iter().zip(&reverse) {
            assert!((a.normal - Vec3::X).norm() < 1e-12);
            assert!((a.depth + 0.25).abs() < 1e-12);
            assert_eq!(a.point_a, b.point_b);
            assert_eq!(a.point_b, b.point_a);
            assert_eq!(a.normal, -b.normal);
        }
    }

    #[test]
    fn short_cylinder_preserves_both_the_rim_and_the_flat_caps() {
        let disk = Shape::Cylinder {
            radius: 3.,
            length: 1.,
        };
        for (axis, extent) in [(Vec3::X, 3.), (Vec3::Z, 0.5)] {
            let pose = |gap| Frame::new(axis * (extent + gap), Quat::IDENTITY);
            assert!(contacts(&disk, Frame::IDENTITY, &SPHERE, pose(1.))
                .unwrap()
                .is_empty());
            let hits = contacts(&disk, Frame::IDENTITY, &SPHERE, pose(0.75)).unwrap();
            assert_eq!(hits.len(), 1);
            assert_eq!(hits[0].depth, -0.25);
            assert_eq!(hits[0].point_a, axis * extent);
            assert_eq!(hits[0].normal, axis);
        }
    }

    #[test]
    fn rejects_invalid_and_unsupported_shapes_in_either_slot() {
        for shape in [
            Shape::Box { size: Vec3::X },
            Shape::Sphere { radius: -1. },
            Shape::Cylinder {
                radius: f64::NAN,
                length: 1.,
            },
            Shape::Cylinder {
                radius: 1.,
                length: 0.,
            },
            Shape::Unsupported,
            Shape::Mesh {
                filename: "part.stl".into(),
                scale: Vec3::new(1., 1., 1.),
                vertices: vec![Vec3::X],
            },
        ] {
            assert!(contacts(&shape, Frame::IDENTITY, &SPHERE, Frame::IDENTITY).is_err());
            assert!(contacts(&SPHERE, Frame::IDENTITY, &shape, Frame::IDENTITY).is_err());
        }
    }
}
