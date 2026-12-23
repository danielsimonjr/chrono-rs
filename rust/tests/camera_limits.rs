//! The size and sample limits of the color camera natively: at most 2^21
//! pixels, and at most 2^21 rays in one image, `factor` squared a pixel.
use chrono_rs::{
    camera::Lens,
    math::{Frame, Quat, Vec3},
    rays::{ColorCamera, Geometry, Integrator, Lighting, Material, Object, Scene, Shot},
};

#[test]
fn the_color_camera_stops_at_its_limits() {
    assert!(ColorCamera::new(2048, 1024, 1.2, Lens::Pinhole).is_some());
    assert!(ColorCamera::new(2049, 1024, 1.2, Lens::Pinhole).is_none());
    assert!(ColorCamera::new(usize::MAX, 2, 1.2, Lens::Pinhole).is_none());
    assert!(ColorCamera::new(0, 1, 1.2, Lens::Pinhole).is_none());
    // A wall behind the camera: every ray misses, which keeps 2^21 rays cheap.
    let wall = Object::new(
        Geometry::Box {
            half: Vec3::new(0.5, 50., 50.),
        },
        Frame::new(Vec3::new(-5.5, 0., 0.), Quat::IDENTITY),
    );
    let scene = Scene::new(vec![wall], vec![Material::default()], [0., 0.]).unwrap();
    let shot = Shot::still(Frame::new(Vec3::ZERO, Quat::IDENTITY), 0., None);
    let lighting = Lighting::default();
    let mut camera = ColorCamera::new(32, 32, 1.2, Lens::Pinhole).unwrap();
    camera.integrator = Integrator::Path;
    for (factor, accepted) in [(45, true), (46, false), (0, false), (1, true)] {
        camera.factor = factor;
        let image = camera.render(&scene, &shot, &lighting, 1);
        assert_eq!(image.is_some(), accepted, "factor {factor}");
    }
}
