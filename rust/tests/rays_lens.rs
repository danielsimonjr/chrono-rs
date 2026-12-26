//! The thin lens of the color camera, `SetDepthOfField` of the Metal back-end: its rays against metal-lens.csv
//! (src/tests/rust/metal-lens.sh, the shader compiled over stand-in MSL types) and the blur of an edge.
use chrono_rs::{
    camera::Lens,
    math::{Frame, Quat, Vec3},
    rays::{Aperture, Background, ColorCamera, Geometry, Lighting, Material, Object, Scene, Shot},
};

/// Each component of the start (m) and the unit direction: some roundings of f32 at the position (3, -2, 1.5) m.
const TOLERANCE: f64 = 1e-6;

#[test]
fn rays_equal_the_metal_shader() {
    let (mut count, mut worst) = (0, 0f64);
    for line in include_str!("metal-lens.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let at = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
        let (right, up, forward, position) = (at(0), at(3), at(6), at(9));
        let (pinhole, origin, expected) = (at(18), at(21), at(24));
        let lens = Aperture {
            radius: v[12],
            focal_distance: v[13],
        };
        let local = Vec3::new(pinhole.dot(forward), -pinhole.dot(right), pinhole.dot(up));
        let (offset, direction) = lens.sample(local, [v[16], v[17]]).unwrap();
        let world = |p: Vec3| forward * p.x - right * p.y + up * p.z;
        let errors = [
            position + world(offset) - origin,
            world(direction) - expected,
        ];
        for e in errors.iter().flat_map(|e| [e.x, e.y, e.z]) {
            worst = worst.max(e.abs());
        }
        count += 1;
    }
    println!("lens rays: {count}, {worst:.1e}");
    assert_eq!(count, 48);
    assert!(worst < TOLERANCE);
}

/// The mean of the image and the columns that see both sides of the edge of a thin black plate at 2 m before a white sky.
fn edge(aperture: Option<Aperture>) -> Option<(f64, usize)> {
    let half = Vec3::new(0.001, 4., 4.);
    let pose = Frame::new(Vec3::new(2.001, 4., 0.), Quat::IDENTITY);
    let black = Material {
        diffuse: Vec3::ZERO,
        specular: Vec3::ZERO,
        ..Material::default()
    };
    let scene = Scene::new(
        vec![Object::new(Geometry::Box { half }, pose)],
        vec![black],
        [0., 0.],
    )
    .unwrap();
    let lighting = Lighting {
        background: Background::Solid(Vec3::splat(1.)),
        ambient: Vec3::ZERO,
        ..Lighting::default()
    };
    let mut camera = ColorCamera::new(64, 1, 2. * 0.5f64.atan(), Lens::Pinhole).unwrap();
    (camera.factor, camera.gamma, camera.aperture) = (24, 1., aperture);
    let shot = Shot::still(Frame::new(Vec3::ZERO, Quat::IDENTITY), 0., None);
    let image = camera.render(&scene, &shot, &lighting, 7)?;
    let mixed = image
        .iter()
        .filter(|p| p.color.x > 0.01 && p.color.x < 0.99);
    let mean = image.iter().map(|p| p.color.x).sum::<f64>() / 64.;
    Some((mean, mixed.count()))
}

#[test]
fn an_edge_is_sharp_at_the_focal_distance() {
    let lens = |radius, focal_distance| {
        Some(Aperture {
            radius,
            focal_distance,
        })
    };
    // A pixel at 2 m is 1/32 m wide.
    let pinhole = edge(None).unwrap();
    assert_eq!(edge(lens(0., 4.)), Some(pinhole));
    assert!((pinhole.0 - 0.5).abs() < 0.01 && pinhole.1 == 0);
    let sharp = edge(lens(0.4, 2.)).unwrap();
    assert!((sharp.0 - 0.5).abs() < 0.01 && sharp.1 <= 2, "{sharp:?}");
    // The circle of confusion is 2 r |1 - d/f|: 0.4 m or 12.8 pixels, whose thin ends hold less than 1 %.
    let blurred = edge(lens(0.4, 4.)).unwrap();
    assert!(
        (blurred.0 - 0.5).abs() < 0.01 && (11..=14).contains(&blurred.1),
        "{blurred:?}"
    );
    for (radius, distance) in [
        (-0.1, 1.),
        (f64::NAN, 1.),
        (1e300, 1.),
        (0.1, 0.),
        (0.1, -1.),
        (0.1, f64::INFINITY),
    ] {
        assert_eq!(edge(lens(radius, distance)), None);
    }
}
