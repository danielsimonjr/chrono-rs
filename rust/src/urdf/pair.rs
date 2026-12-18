//! Narrow-phase queries between URDF collision primitives.
use super::{Result, Shape};
use crate::{
    geometry::{sphere_sphere, Capsule, Contact, Cuboid, Sphere},
    math::Frame,
};

enum Primitive {
    Sphere(Sphere),
    Cuboid(Cuboid),
    Capsule(Capsule),
}

fn primitive(shape: &Shape) -> Result<Primitive> {
    match *shape {
        Shape::Sphere { radius } => Sphere::new(radius).map(Primitive::Sphere),
        Shape::Box { size } => Cuboid::new(size).map(Primitive::Cuboid),
        Shape::Cylinder { radius, length } => {
            // The inscribed capsule preserves the cylinder's axial extent.
            // A short, wide cylinder reduces to a sphere of radius length/2.
            if !radius.is_finite() || !length.is_finite() || radius <= 0. || length <= 0. {
                return Err("invalid cylinder dimensions".into());
            }
            let r = radius.min(length * 0.5);
            Capsule::new(r, length - 2. * r).map(Primitive::Capsule)
        }
        Shape::Mesh { .. } | Shape::Unsupported => {
            return Err("URDF pair contacts require primitive shapes".into());
        }
    }
    .ok_or_else(|| "invalid URDF collision dimensions".into())
}

pub(super) fn contacts(a: &Shape, fa: Frame, b: &Shape, fb: Frame) -> Result<Vec<Contact>> {
    Ok(query(primitive(a)?, fa, primitive(b)?, fb))
}

fn query(a: Primitive, fa: Frame, b: Primitive, fb: Frame) -> Vec<Contact> {
    use Primitive::*;
    match (a, b) {
        (Cuboid(a), Cuboid(b)) => a.contact_cuboid(fa, b, fb),
        (Cuboid(a), Capsule(b)) => a.contact_capsule(fa, b, fb),
        (Capsule(a), Capsule(b)) => a.contact_capsule(fa, b, fb),
        (Cuboid(a), Sphere(b)) => a
            .contact_sphere(fa, fb.position, b, 0.)
            .into_iter()
            .collect(),
        (Capsule(a), Sphere(b)) => a
            .contact_sphere(fa, fb.position, b.radius(), 0.)
            .into_iter()
            .collect(),
        (Sphere(a), Sphere(b)) => {
            sphere_sphere(fa.position, a.radius(), fb.position, b.radius(), 0.)
                .into_iter()
                .collect()
        }
        // The asymmetric geometry queries take box before capsule before
        // sphere. Restore the caller's order for both the normal and points.
        (a @ Sphere(_), b @ (Cuboid(_) | Capsule(_))) | (a @ Capsule(_), b @ Cuboid(_)) => {
            let mut hits = query(b, fb, a, fa);
            for hit in &mut hits {
                hit.normal = -hit.normal;
                std::mem::swap(&mut hit.point_a, &mut hit.point_b);
            }
            hits
        }
    }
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
        assert_eq!(forward.len(), 1);
        assert_eq!(reverse.len(), 1);
        assert!((forward[0].normal - Vec3::X).norm() < 1e-12);
        assert!((forward[0].depth + 0.25).abs() < 1e-12);
        assert_eq!(forward[0].point_a, reverse[0].point_b);
        assert_eq!(forward[0].point_b, reverse[0].point_a);
        assert_eq!(forward[0].normal, -reverse[0].normal);
    }

    #[test]
    fn short_cylinder_uses_inscribed_sphere() {
        let disk = Shape::Cylinder {
            radius: 3.,
            length: 1.,
        };
        for axis in [Vec3::X, Vec3::Z] {
            let pose = |x| Frame::new(axis * x, Quat::IDENTITY);
            assert!(contacts(&disk, Frame::IDENTITY, &SPHERE, pose(1.6))
                .unwrap()
                .is_empty());
            let hits = contacts(&disk, Frame::IDENTITY, &SPHERE, pose(1.25)).unwrap();
            assert_eq!(hits[0].depth, -0.25);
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
