//! Candidate contact points for a horizontal plane with world +Z normal.
use super::{Result, Shape};
use crate::math::{Frame, Vec3};
use core::f64::consts::FRAC_1_SQRT_2;

/// Return world-space samples before filtering by the plane height.
pub(super) fn points(shape: &Shape, pose: Frame) -> Result<Vec<Vec3>> {
    if !pose.position.is_finite()
        || !pose.rotation.is_finite()
        || (pose.rotation.norm() - 1.).abs() > 1e-10
    {
        return Err("invalid collision pose".into());
    }
    let positive = |d: f64| d.is_finite() && d > 0.;
    let samples = match *shape {
        Shape::Unsupported => Vec::new(),
        Shape::Mesh {
            scale,
            ref vertices,
            ..
        } => {
            super::collision::validate_scale(scale)?;
            vertices
                .iter()
                .map(|v| {
                    let local = Vec3::new(v.x * scale.x, v.y * scale.y, v.z * scale.z);
                    pose.transform_point(local)
                })
                .collect()
        }
        Shape::Sphere { radius } => {
            if !positive(radius) {
                return Err("invalid collision sphere radius".into());
            }
            vec![pose.position - Vec3::Z * radius]
        }
        Shape::Box { size } => {
            if ![size.x, size.y, size.z].into_iter().all(positive) {
                return Err("invalid collision box dimensions".into());
            }
            let half = size * 0.5;
            let mut vertices = Vec::with_capacity(8);
            for z in [-half.z, half.z] {
                for y in [-half.y, half.y] {
                    for x in [-half.x, half.x] {
                        vertices.push(pose.transform_point(Vec3::new(x, y, z)));
                    }
                }
            }
            vertices
        }
        Shape::Cylinder { radius, length } => {
            if !positive(radius) || !positive(length) {
                return Err("invalid collision cylinder dimensions".into());
            }
            // Project gravity onto the local rim plane. Starting here captures
            // the exact minimum even between the usual 45-degree samples.
            // Flat rims start on local +X, also for a half-turn about X or Y.
            let down = pose.rotation.conjugate().rotate(-Vec3::Z);
            let slope = crate::math::hypot(down.x, down.y);
            let u = if slope <= 8. * f64::EPSILON {
                Vec3::X
            } else {
                Vec3::new(down.x, down.y, 0.) / slope
            };
            let v = Vec3::new(-u.y, u.x, 0.);
            let a = (u + v) * FRAC_1_SQRT_2;
            let b = (v - u) * FRAC_1_SQRT_2;
            let mut rims = Vec::with_capacity(16);
            for z in [-0.5 * length, 0.5 * length] {
                for radial in [u, a, v, b, -u, -a, -v, -b] {
                    rims.push(pose.transform_point(radial * radius + Vec3::Z * z));
                }
            }
            rims
        }
    };
    if samples.iter().any(|p| !p.is_finite()) {
        return Err("collision sample overflow".into());
    }
    Ok(samples)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    #[test]
    fn sphere_bottom_and_all_box_corners() {
        let pose = Frame::new(Vec3::new(1., 2., 3.), Quat::from_axis_angle(Vec3::X, 0.7));
        assert_eq!(
            points(&Shape::Sphere { radius: 2. }, pose).unwrap(),
            [Vec3::new(1., 2., 1.)]
        );
        let samples = points(
            &Shape::Box {
                size: Vec3::new(2., 4., 6.),
            },
            pose,
        )
        .unwrap();
        assert_eq!(samples.len(), 8);
        for i in 0..8 {
            let p = pose.inverse_transform_point(samples[i]);
            assert!(
                (Vec3::new(p.x.abs(), p.y.abs(), p.z.abs()) - Vec3::new(1., 2., 3.)).norm() < 1e-12
            );
            assert!(!samples[..i].contains(&samples[i]));
        }
        assert!(points(&Shape::Unsupported, pose).unwrap().is_empty());
    }

    #[test]
    fn tilted_rims_start_at_exact_minima_and_are_uniform() {
        let pose = Frame::new(
            Vec3::Z * 3.,
            Quat::from_axis_angle(Vec3::new(1., 2., 3.), 1.3),
        );
        let axis = pose.rotation.rotate(Vec3::Z);
        let samples = points(
            &Shape::Cylinder {
                radius: 2.,
                length: 6.,
            },
            pose,
        )
        .unwrap();
        assert_eq!(samples.len(), 16);
        for (rim, z) in samples.as_chunks::<8>().0.iter().zip([-3., 3.]) {
            let center = pose.position + axis * z;
            let low = center.z - 2. * (1. - axis.z * axis.z).sqrt();
            assert!((rim[0].z - low).abs() < 1e-12);
            for i in 0..8 {
                let v = rim[i] - center;
                assert!(v.dot(axis).abs() < 1e-12);
                assert!((v.norm() - 2.).abs() < 1e-12);
                assert!((v.dot(rim[(i + 1) % 8] - center) - 4. * FRAC_1_SQRT_2).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn flat_rims_have_stable_azimuth() {
        for angle in [0., core::f64::consts::PI] {
            let pose = Frame::new(Vec3::ZERO, Quat::from_axis_angle(Vec3::X, angle));
            let samples = points(
                &Shape::Cylinder {
                    radius: 1.,
                    length: 4.,
                },
                pose,
            )
            .unwrap();
            assert_eq!(samples[0], pose.transform_point(Vec3::new(1., 0., -2.)));
            assert_eq!(samples[8], pose.transform_point(Vec3::new(1., 0., 2.)));
        }
    }

    #[test]
    fn mesh_scales_in_local_axes_before_rotation() {
        let pose = Frame::new(
            Vec3::X,
            Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2),
        );
        let mesh = |scale, vertices| Shape::Mesh {
            filename: "fixture.obj".into(),
            scale,
            vertices,
        };
        let scale = Vec3::new(-2., 3., 0.5);
        assert!(points(&mesh(scale, vec![]), pose).unwrap().is_empty());
        let world = points(&mesh(scale, vec![Vec3::new(1., 2., 3.)]), pose).unwrap();
        assert!((world[0] - Vec3::new(-5., -2., 1.5)).norm() < 1e-12);
        assert!(points(&mesh(Vec3::ZERO, vec![]), pose).is_err());
        assert!(points(&mesh(scale, vec![Vec3::X * f64::MAX]), pose).is_err());
        assert!(points(&mesh(scale, vec![Vec3::new(f64::NAN, 0., 0.)]), pose).is_err());
    }

    #[test]
    fn rejects_bad_geometry_pose_and_overflow() {
        for d in [0., -1., f64::NAN, f64::INFINITY] {
            for shape in [
                Shape::Sphere { radius: d },
                Shape::Box {
                    size: Vec3::new(1., d, 1.),
                },
                Shape::Cylinder {
                    radius: d,
                    length: 1.,
                },
                Shape::Cylinder {
                    radius: 1.,
                    length: d,
                },
            ] {
                assert!(points(&shape, Frame::IDENTITY).is_err());
            }
        }
        let bad = Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(0., 0., 0., 0.),
        };
        assert!(points(&Shape::Sphere { radius: 1. }, bad).is_err());
        let huge = Frame::new(-Vec3::Z * f64::MAX, Quat::IDENTITY);
        assert!(points(&Shape::Sphere { radius: f64::MAX }, huge).is_err());
    }
}
