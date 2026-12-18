//! CPU depth-camera regressions against depth_cam_raygen.cu.
use chrono_rs::{
    camera::{DepthCamera, Label, Lens},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
};
use std::f64::consts::{FRAC_PI_2, PI};

fn sphere(center: Vec3, radius: f64) -> Body {
    let mut body = Body::new(1., center).unwrap();
    body.radius = radius;
    body
}

fn pinhole(width: usize, height: usize) -> DepthCamera {
    DepthCamera::new(width, height, FRAC_PI_2, 0.01, 20., Lens::Pinhole).unwrap()
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-11, "{a:?} vs {b:?}");
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-10, "{a} vs {b}");
}

#[test]
fn pixel_centers_use_horizontal_fov_and_bottom_up_row_order() {
    let camera = pinhole(4, 2);
    let mut world = System::new(Vec3::ZERO);
    // x forward, y left, z up. Both axes have a 2/width step.
    let mut expected = Vec::new();
    for (row, z) in [-0.25, 0.25].into_iter().enumerate() {
        for (col, y) in [0.75, 0.25, -0.25, -0.75].into_iter().enumerate() {
            let dir = Vec3::new(1., y, z).normalized();
            near(camera.direction(col, row).unwrap(), dir);
            let range = 2. + (row * 4 + col) as f64;
            world.add_body(sphere(dir * (range + 0.125), 0.125));
            expected.push(range);
        }
    }
    let image = camera.capture(&world, Frame::IDENTITY, None).unwrap();
    assert_eq!(image.len(), 8);
    for (measured, range) in image.into_iter().zip(expected) {
        close(measured, range);
    }
    assert!(camera.direction(4, 0).is_none());
    assert!(camera.direction(0, 2).is_none());
}

#[test]
fn nearest_visible_primitive_wins_regardless_of_insertion_order() {
    let mut world = System::new(Vec3::ZERO);
    let wall = world.add_body(Body::cuboid(1., 8. * Vec3::X, Vec3::new(2., 20., 20.)).unwrap());
    let capsule = world.add_body(Body::capsule(1., 5. * Vec3::X, 0.5, 2.).unwrap());
    let mount = world.add_body(sphere(2. * Vec3::X, 0.25));
    world.add_body(Body::new(1., Vec3::X).unwrap());
    let camera = pinhole(3, 1);
    let image = camera.capture(&world, Frame::IDENTITY, None).unwrap();
    close(image[1], 1.75);
    // The camera reports slant range to the plane at x=7.
    close(image[0], 7. * 13_f64.sqrt() / 3.);
    close(image[2], image[0]);
    close(
        camera
            .capture(&world, Frame::IDENTITY, Some(mount))
            .unwrap()[1],
        4.5,
    );
    world.body_mut(mount).unwrap().position = 10. * Vec3::Y;
    close(
        camera
            .capture(&world, Frame::IDENTITY, Some(capsule))
            .unwrap()[1],
        7.,
    );
    assert_eq!(
        camera.capture(&world, Frame::IDENTITY, Some(wall)).unwrap()[0],
        20.
    );
}

#[test]
fn rotated_camera_sees_the_end_cap_of_a_rotated_capsule() {
    let origin = Vec3::new(1., 2., 3.);
    let mut world = System::new(Vec3::ZERO);
    let mut capsule = Body::capsule(1., origin + 6. * Vec3::Y, 0.25, 3.).unwrap();
    capsule.orientation = Quat::from_axis_angle(Vec3::X, -FRAC_PI_2);
    world.add_body(capsule);
    let camera = pinhole(1, 1);
    near(camera.direction(0, 0).unwrap(), Vec3::X);
    let pose = Frame::new(origin, Quat::from_axis_angle(Vec3::Z, FRAC_PI_2));
    close(camera.capture(&world, pose, None).unwrap()[0], 4.25);
    assert_eq!(
        camera
            .capture(&world, Frame::new(origin, Quat::IDENTITY), None)
            .unwrap(),
        [20.]
    );
}

#[test]
fn near_cutoff_excludes_the_entire_foreground_object_and_far_misses_saturate() {
    let mut world = System::new(Vec3::ZERO);
    let camera = DepthCamera::new(1, 1, 1., 1., 5., Lens::Pinhole).unwrap();
    let sample = |world: &System| camera.capture(world, Frame::IDENTITY, None).unwrap()[0];
    close(sample(&world), 5.);
    world.add_body(sphere(0.5 * Vec3::X, 0.25));
    world.add_body(sphere(6. * Vec3::X, 0.5));
    close(sample(&world), 5.);
    world.add_body(sphere(3. * Vec3::X, 0.25));
    close(sample(&world), 2.75);
}

#[test]
fn lens_models_preserve_the_center_and_correct_off_axis_rays() {
    let camera = |lens| DepthCamera::new(3, 1, FRAC_PI_2, 0.01, 20., lens).unwrap();
    let fov = camera(Lens::Fov);
    near(fov.direction(1, 0).unwrap(), Vec3::X);
    // r_d = 2/3 gives tan(pi/3) / (2 tan(pi/4)).
    near(
        fov.direction(2, 0).unwrap(),
        Vec3::new(1., -3_f64.sqrt() / 2., 0.).normalized(),
    );
    let [k1, k2, k3] = [0.01, -0.002, 0.0005];
    let radial = camera(Lens::Radial([k1, k2, k3]));
    near(radial.direction(1, 0).unwrap(), Vec3::X);
    let ray = radial.direction(2, 0).unwrap();
    // Check the inverse series by applying the original radial distortion.
    let r = -ray.y / ray.x;
    let distorted = r * (1. + k1 * r * r + k2 * r.powi(4) + k3 * r.powi(6));
    close(distorted, 2. / 3.);
    near(
        radial.direction(0, 0).unwrap(),
        Vec3::new(ray.x, -ray.y, 0.),
    );
}

#[test]
fn malformed_settings_and_invalid_transforms_fail_cleanly() {
    for (w, h, fov, near, far) in [
        (0, 1, 1., 0., 10.),
        (1, 0, 1., 0., 10.),
        (usize::MAX, 2, 1., 0., 10.),
        (1, 1, 0., 0., 10.),
        (1, 1, PI, 0., 10.),
        (1, 1, f64::NAN, 0., 10.),
        (1, 1, 1., -1., 10.),
        (1, 1, 1., 1., 1.),
        (1, 1, 1., 0., f64::INFINITY),
    ] {
        assert!(DepthCamera::new(w, h, fov, near, far, Lens::Pinhole).is_none());
    }
    assert!(DepthCamera::new(1, 1, 1., 0., 10., Lens::Radial([0., f64::NAN, 0.])).is_none());
    let camera = pinhole(1, 1);
    let world = System::new(Vec3::ZERO);
    for pose in [
        Frame {
            position: Vec3::new(f64::NAN, 0., 0.),
            ..Frame::IDENTITY
        },
        Frame {
            rotation: Quat::new(0., 0., 0., 0.),
            ..Frame::IDENTITY
        },
    ] {
        assert!(camera.capture(&world, pose, None).is_none());
    }
}

#[test]
fn segmentation_uses_the_same_visibility_clipping_and_pixel_order_as_depth() {
    let camera = DepthCamera::new(3, 3, FRAC_PI_2, 1., 8., Lens::Pinhole).unwrap();
    let pose = Frame::IDENTITY;
    let mut world = System::new(Vec3::ZERO);
    let rear = world.add_body(sphere(5. * Vec3::X, 0.5));
    let front = world.add_body(sphere(3. * Vec3::X, 0.5));
    let corner = world.add_body(sphere(camera.direction(0, 0).unwrap() * 4., 0.25));
    world.add_body(sphere(camera.direction(2, 0).unwrap() * 0.5, 0.1));
    world.add_body(sphere(camera.direction(2, 2).unwrap() * 9., 0.25));
    let labels: Vec<_> = (0..5)
        .map(|i| Label {
            class_id: 42 + i / 2,
            instance_id: u16::MAX - i,
        })
        .collect();
    for (ignore, visible, range) in [(None, front, 2.5), (Some(front), rear, 4.5)] {
        let depth = camera.capture(&world, pose, ignore).unwrap();
        let image = camera.segment(&world, pose, ignore, &labels).unwrap();
        let mut expected = vec![Label::default(); 9];
        expected[0] = labels[corner];
        expected[4] = labels[visible];
        assert_eq!(image, expected);
        close(depth[0], 3.75);
        close(depth[4], range);
        for (label, meters) in image.iter().zip(depth) {
            assert_eq!(*label == Label::default(), meters == 8.);
        }
    }
    assert!(camera.segment(&world, pose, None, &labels[..4]).is_none());
}
