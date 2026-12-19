//! Compare the four camera panels produced by color-camera.mjs with native Rust.
use chrono_rs::{
    camera::{DepthCamera, Lens, Lighting},
    image::{depth_rgba, grayscale, normal_rgba, CameraNoise},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
};
use std::{env, fs};

fn main() {
    const W: usize = 400;
    const H: usize = 240;
    let mut scene = System::default();
    let mut floor = Body::cuboid(1., Vec3::new(6., 0., -0.1), Vec3::new(16., 16., 0.2)).unwrap();
    floor.fixed = true;
    scene.add_body(floor);
    let mut sphere = Body::new(1., Vec3::new(4.6, 1.45, 0.72)).unwrap();
    sphere.radius = 0.72;
    scene.add_body(sphere);
    let mut cube = Body::cuboid(1., Vec3::new(5.4, 0.1, 0.93), Vec3::new(1.2, 1.2, 1.86)).unwrap();
    cube.orientation = Quat::from_axis_angle(Vec3::Z, 0.48);
    scene.add_body(cube);
    scene.add_body(Body::cylinder(1., Vec3::new(4.45, -1.35, 0.67), 0.62, 1.34).unwrap());
    let mut bar = Body::capsule(1., Vec3::new(3.25, 0.18, 0.18), 0.18, 1.16).unwrap();
    bar.orientation = Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
    scene.add_body(bar);

    let camera = DepthCamera::new(W, H, 1.08, 0., 14., Lens::Pinhole).unwrap();
    let pose = Frame::new(2.15 * Vec3::Z, Quat::from_axis_angle(Vec3::Y, 0.31));
    let colors = [
        [208, 219, 227],
        [255, 110, 64],
        [54, 123, 209],
        [38, 190, 159],
        [255, 193, 52],
    ];
    let lighting = Lighting {
        direction: Vec3::new(-1., 1., 2.),
        ambient: 0.3,
        background: [23, 36, 60],
    };
    let color = camera.rgba(&scene, pose, None, &colors, lighting).unwrap();
    let depth: Vec<_> = camera
        .capture(&scene, pose, None)
        .unwrap()
        .into_iter()
        .map(|x| x as f32)
        .collect();
    let depth = depth_rgba(&depth, Some([2., 8.])).unwrap();
    let normals: Vec<_> = camera
        .normals(&scene, pose, None)
        .unwrap()
        .into_iter()
        .flat_map(|n| [n.x as f32, n.y as f32, n.z as f32])
        .collect();
    let normals = normal_rgba(&normals).unwrap();
    let mut noisy = color.clone();
    CameraNoise::PixelDependent {
        slope: 0.003,
        intercept: 0.0001,
    }
    .apply(&mut noisy, 177)
    .unwrap();
    let gray = grayscale(&noisy).unwrap();

    let bytes = fs::read(env::args_os().nth(1).expect("expected camera.ppm")).unwrap();
    let header = format!("P6\n{} {}\n255\n", 2 * W, 2 * H);
    let output = bytes
        .strip_prefix(header.as_bytes())
        .expect("invalid PPM header");
    assert_eq!(output.len(), 12 * W * H);
    // PPM rows run top to bottom within each panel. The sensor starts at the lower left.
    let mut max_delta = [0; 4];
    for (i, pixel) in output.as_chunks::<3>().0.iter().enumerate() {
        let x = i % (2 * W);
        let y = i / (2 * W);
        let panel = x / W + 2 * (y / H);
        let p = x % W + W * (H - 1 - y % H);
        for (c, &actual) in pixel.iter().enumerate() {
            let expected = match panel {
                0 => color[4 * p + c],
                1 => depth[4 * p + c],
                2 => normals[4 * p + c],
                _ => gray[p],
            };
            max_delta[panel] = max_delta[panel].max(actual.abs_diff(expected));
        }
    }
    // libm differences can put a sample on the opposite side of a byte boundary.
    assert!(
        max_delta.iter().all(|&d| d <= 1),
        "channel errors {max_delta:?}"
    );
    println!("{} pixels per panel, max byte errors {max_delta:?}", W * H);
}
