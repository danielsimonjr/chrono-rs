//! Recreate the scene from web/lidar-cloud.mjs. With a CSV argument,
//! compare its WebAssembly output against a native capture. Otherwise
//! write the native XYZI cloud to stdout.
use chrono_rs::{
    lidar::{point_cloud, Lidar, Noise},
    math::{Frame, Vec3},
    physics::{Body, System},
};
use std::{env, fs, io};

fn main() -> io::Result<()> {
    let mut scene = System::new(Vec3::ZERO);
    let mut sphere = Body::new(1., 5. * Vec3::X).unwrap();
    sphere.radius = 1.;
    for mut body in [
        Body::cuboid(1., 12.5 * Vec3::X, Vec3::new(1., 14., 6.)).unwrap(),
        sphere,
        Body::cuboid(1., Vec3::new(7., 2.8, -0.3), Vec3::new(1., 2., 2.5)).unwrap(),
    ] {
        body.fixed = true;
        scene.add_body(body);
    }
    let sensor = Lidar::new(101, 49, 1.3, -0.32, 0.32, 0., 100.).unwrap();
    let scan = sensor.scan(&scene, Frame::IDENTITY, None).unwrap();
    let noise = Noise {
        range: 0.02,
        horizontal: 0.001,
        vertical: 0.0005,
        intensity: 0.01,
    };
    let cloud = point_cloud(&scan, 0.45, noise, 12345).unwrap();
    let Some(path) = env::args_os().nth(1) else {
        return cloud.write_csv(io::stdout().lock());
    };
    let csv = fs::read_to_string(path)?;
    assert_eq!(csv.lines().count(), cloud.points.len());
    let mut max_error = 0_f64;
    for (row, point) in csv.lines().zip(&cloud.points) {
        let p = point.position;
        let mut fields = row.split(',');
        for expected in [p.x, p.y, p.z, point.intensity] {
            let value: f64 = fields.next().unwrap().parse().unwrap();
            assert!(value.is_finite());
            max_error = max_error.max((expected - value).abs());
        }
        assert!(fields.next().is_none());
    }
    println!(
        "{} XYZI points, maximum absolute error {max_error:e}",
        cloud.points.len()
    );
    assert!(max_error < 1e-10);
    Ok(())
}
