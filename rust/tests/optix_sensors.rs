//! The lidar, radar, depth, normal and segmentation shaders of chrono_sensor
//! against the f64 rays. The C++ program evaluates the shaders in f32.
#[path = "common/rays.rs"]
mod common;
use chrono_rs::{
    camera::{DepthCamera, Label, Lens},
    lidar::{Beam, BeamShape, Lidar, ReturnMode},
    math::Vec3,
    radar::Radar,
    rays::{Geometry, Material, Random, Ray, Shot},
};
use common::{read, turned, Run, World};
use std::f64::consts::TAU;

// Rounding of the C++ rays moves a hit point by a few units in the last place
// of the coordinates, which reach 8 m. The range error grows with the inverse
// of the incidence cosine. The f32 quadratic of a cylinder or sphere loses a
// few more bits.
const MOVE: f64 = 6e-6;
// An angle of the sensor that moves a hit point by the same distance.
const TURN: f64 = 2e-6;

fn worlds() -> Vec<World> {
    read(include_str!("optix-sensors.csv"), false, |_, v| Material {
        lidar_intensity: v[0],
        radar_backscatter: v[1],
        label: Label {
            class_id: v[2] as u16,
            instance_id: v[3] as u16,
        },
        ..Material::default()
    })
}

/// `cylinder.cu` reports the normal (0, 1, 0) for both end disks, whose
/// normal is (0, 0, ±1). Return the wrong normal in world coordinates.
fn disk(world: &World, ray: &Ray) -> Option<Vec3> {
    let hit = world.scene.nearest(ray)?;
    let o = &world.scene.objects()[hit.object];
    let [first, last] = world.keys;
    let t = ((ray.time - first) / (last - first)).clamp(0., 1.);
    let column = |v: Vec3| {
        let (a, b) = (o.start.rotation.rotate(v), o.end.rotation.rotate(v));
        a + (b - a) * t
    };
    let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(column);
    let normal = world.scene.surface(ray, &hit)?.normal;
    let axial = normal.dot(x.cross(y).normalized()).abs() > 1. - 1e-9;
    let cylinder = matches!(o.geometry, Geometry::Cylinder { .. });
    (cylinder && axial).then(|| z.cross(x).normalized())
}

/// Largest error of the accepted rows, the number of rays that needed a turned
/// sensor, and the number of hits on the end disk of a cylinder.
#[derive(Debug, Default)]
struct Tally {
    rays: usize,
    hits: usize,
    edges: usize,
    disks: usize,
    peak: f64,
    /// Rays that no turned sensor explains.
    failed: Vec<(usize, f64)>,
}

impl Tally {
    /// Compare each row with the same row of the images, one image for each
    /// turned shot. `error` is infinite for a different surface.
    fn compare<T>(&mut self, images: &[Vec<T>], error: impl Fn(usize, &T) -> f64) {
        for i in 0..images[0].len() {
            self.rays += 1;
            let mut errors = images.iter().map(|image| error(i, &image[i]));
            let first = errors.next().unwrap();
            if first <= 1. {
                self.peak = self.peak.max(first);
                continue;
            }
            let rest: Vec<f64> = errors.collect();
            if !rest.iter().any(|&e| e <= 1.) {
                self.failed.push((i, first));
            }
            self.edges += 1;
        }
    }
}

fn beam(run: &Run) -> Beam {
    let p = &run.parameters;
    Beam {
        sample_radius: p[5] as usize,
        horizontal: p[7],
        vertical: p[8],
        // The branches of lidar_raygen.cu are in the reverse order.
        shape: [BeamShape::Elliptical, BeamShape::Rectangular][p[6] as usize],
        mode: ReturnMode::Mean,
    }
}

#[test]
fn lidar_images_match_the_shaders() {
    let mut tally = Tally::default();
    for world in worlds() {
        let World { scene, runs, .. } = &world;
        for run in runs.iter().filter(|r| r.sensor < 2) {
            let p = &run.parameters;
            let (near, far) = (p[3], 1.5 * p[4]);
            let lidar = Lidar::new(run.width, run.height, p[0].min(TAU), p[1], p[2], near, far);
            let lidar = lidar.unwrap();
            let beam = beam(run);
            let offsets = beam.offsets(run.width * run.height).unwrap();
            let side = 2 * beam.sample_radius - 1;
            // Range, intensity with the normals of the shader, and incidence.
            let trace = |shot: &Shot| -> Vec<[f64; 3]> {
                let mut image = Vec::new();
                for i in 0..run.rows.len() {
                    let (x, y) = (i % (run.width * side), i / (run.width * side));
                    let (column, row) = (x / side, y / side);
                    let (dx, dy) = (x % side, y % side);
                    // The elliptical branch swaps the two sample indices.
                    let sample = match beam.shape {
                        BeamShape::Elliptical => dx * side + dy,
                        BeamShape::Rectangular => dy * side + dx,
                    };
                    let (theta, phi) = offsets[sample];
                    let (azimuth, elevation) = lidar.angles(column, row);
                    let (s, c) = (azimuth + theta).sin_cos();
                    let (z, xy) = (elevation + phi).sin_cos();
                    let u = column as f64 / run.width as f64;
                    let ray = shot
                        .ray(u, Vec3::new(xy * c, xy * s, z), near, far)
                        .unwrap();
                    image.push(scene.nearest(&ray).map_or([0.; 3], |hit| {
                        let surface = scene.surface(&ray, &hit).unwrap();
                        let gain = scene.materials()[surface.material].lidar_intensity;
                        let normal = disk(&world, &ray).unwrap_or(surface.normal);
                        let cosine = normal.dot(ray.direction).abs();
                        let incidence = surface.normal.dot(ray.direction).abs();
                        [hit.range, gain * cosine, incidence]
                    }));
                }
                image
            };
            let images: Vec<_> = turned(&run.shot, TURN).iter().map(trace).collect();
            tally.compare(&images, |i, &[range, intensity, incidence]| {
                let row = &run.rows[i];
                let cosine = incidence.max(1e-3);
                // The normal of a small object turns with the hit point.
                ((range - row[0]).abs() * cosine).max((intensity - row[1]).abs() * cosine.min(0.2))
                    / MOVE
            });
            tally.hits += images[0].iter().filter(|v| v[0] > 0.).count();
            // The scan reduces the same rays.
            let scan = lidar.scan_scene(scene, &run.shot, beam).unwrap();
            for (i, hit) in scan.iter().enumerate() {
                let (column, row) = (i % run.width, i / run.width);
                let sum = (0..side * side).filter_map(|k| {
                    let (x, y) = (column * side + k % side, row * side + k / side);
                    let [range, _, _] = images[0][y * run.width * side + x];
                    (range > 0.).then_some(range)
                });
                let ranges: Vec<f64> = sum.collect();
                let mean = ranges.iter().sum::<f64>() / ranges.len().max(1) as f64;
                assert!((hit.range - mean).abs() < 1e-9 * mean.max(1.));
            }
        }
    }
    println!("{tally:?}");
    assert!(tally.failed.is_empty());
}

#[test]
fn radar_images_match_the_shader() {
    let mut tally = Tally::default();
    for world in worlds() {
        let World { scene, runs, .. } = &world;
        for run in runs.iter().filter(|r| r.sensor == 2) {
            let p = &run.parameters;
            let radar = Radar::new(run.width, run.height, p[0], p[1], p[2], 1.5 * p[3]).unwrap();
            let velocity = Vec3::new(p[4], p[5], p[6]);
            let images: Vec<_> = (turned(&run.shot, TURN).iter())
                .map(|shot| radar.scan_scene(scene, shot, velocity).unwrap())
                .collect();
            tally.compare(&images, |i, hit| {
                let row = &run.rows[i];
                // The shader reports the angles of the left and lower edge of
                // a pixel, but traces its center.
                let (dx, dy) = (p[0] / run.width as f64, p[1] / run.height as f64);
                assert!((row[1] + 0.5 * dx - hit.azimuth).abs() < 1e-6);
                assert!((row[2] + 0.5 * dy - hit.elevation).abs() < 1e-6);
                if hit.body.is_none() || row[0] == 0. {
                    return if hit.range == row[0] {
                        0.
                    } else {
                        f64::INFINITY
                    };
                }
                if hit.body != Some(row[7] as usize) {
                    return f64::INFINITY;
                }
                let o = &scene.objects()[row[7] as usize];
                let cpp = Vec3::new(row[3], row[4], row[5]);
                if o.velocity == Vec3::ZERO && o.spin == Vec3::ZERO {
                    // The shader reports a target at rest without velocity,
                    // also for a moving sensor.
                    assert_eq!(cpp, Vec3::ZERO);
                    assert!((hit.velocity.norm() - velocity.norm()).abs() < 1e-12);
                } else {
                    assert!((cpp - hit.velocity).norm() < 1e-4 / hit.rcs.max(1e-2));
                }
                let (column, line) = (i % run.width, i / run.width);
                let u = column as f64 / run.width as f64;
                let local = radar.direction(column, line).unwrap();
                let ray = run.shot.ray(u, local, p[2], 1.5 * p[3]).unwrap();
                let hit_surface = scene.nearest(&ray).unwrap();
                let material = scene.surface(&ray, &hit_surface).unwrap().material;
                let cosine = hit.rcs / scene.materials()[material].radar_backscatter;
                let error = (hit.range - row[0]).abs() * cosine.max(1e-3) / MOVE;
                if let Some(wrong) = disk(&world, &ray) {
                    let gain = scene.materials()[material].radar_backscatter;
                    let rcs = gain * wrong.dot(ray.direction).abs();
                    return error.max((rcs - row[6]).abs() / MOVE);
                }
                error.max((hit.rcs - row[6]).abs() * cosine.clamp(1e-3, 0.2) / MOVE)
            });
            tally.hits += images[0].iter().filter(|r| r.body.is_some()).count();
        }
    }
    println!("{tally:?}");
    assert!(tally.failed.is_empty());
}

#[test]
fn geometric_cameras_match_the_shaders() {
    for sensor in 3..6 {
        let mut tally = Tally::default();
        for world in worlds() {
            let World { scene, runs, .. } = &world;
            // The odd image belongs to the next test.
            for run in runs.iter().filter(|r| r.sensor == sensor && r.height > 1) {
                let p = &run.parameters;
                let lens = [Lens::Pinhole, Lens::Fov, Lens::Radial([p[2], p[3], p[4]])];
                // Only the depth shader has a limit. It saturates there.
                let far = if sensor == 3 { p[5] } else { 1e3 };
                let camera =
                    DepthCamera::new(run.width, run.height, p[0], 1e-3, far, lens[p[1] as usize])
                        .unwrap();
                let seed = p[6] as u32;
                let images: Vec<_> = (turned(&run.shot, TURN).iter())
                    .map(|shot| camera.surfaces_scene(scene, shot, seed).unwrap())
                    .collect();
                let mut disks = 0;
                let caps: Vec<Option<Vec3>> = (0..run.rows.len())
                    .map(|i| {
                        let u = if run.shot.time[1] > run.shot.time[0] {
                            Random::new(seed, i as u32).uniform()
                        } else {
                            0.
                        };
                        let local = camera.direction(i % run.width, i / run.width).unwrap();
                        disk(&world, &run.shot.ray(u, local, 1e-3, far).unwrap())
                    })
                    .collect();
                tally.compare(&images, |i, pixel| {
                    let row = &run.rows[i];
                    match sensor {
                        3 => {
                            let u = if run.shot.time[1] > run.shot.time[0] {
                                Random::new(seed, i as u32).uniform()
                            } else {
                                0.
                            };
                            let local = camera.direction(i % run.width, i / run.width).unwrap();
                            let ray = run.shot.ray(u, local, 1e-3, far).unwrap();
                            let cosine = pixel.normal.dot(ray.direction).abs();
                            (pixel.depth - row[0]).abs() * cosine.max(1e-3) / MOVE
                        }
                        4 => {
                            let cpp = Vec3::new(row[0], row[1], row[2]);
                            // Normals turn on a radius of at least 0.3 m.
                            (cpp - caps[i].unwrap_or(pixel.normal)).norm() * 0.05 / MOVE
                        }
                        _ => {
                            let label = [pixel.label.class_id, pixel.label.instance_id];
                            let same = label.map(f64::from) == [row[0], row[1]];
                            if same {
                                0.
                            } else {
                                f64::INFINITY
                            }
                        }
                    }
                });
                disks += caps.iter().flatten().count();
                tally.disks += disks;
                tally.hits += images[0].iter().filter(|q| q.depth < far).count();
            }
        }
        println!("sensor {sensor}: {tally:?}");
        assert!(tally.failed.is_empty());
    }
}

// The five ray generation programs apply the FOV lens when d.x > 1e-5 or
// abs(d.y) > 1e-5. The sign of d.x is not removed, so the rays of the center row
// with a negative x keep the directions of a pinhole camera.
#[test]
fn the_fov_lens_is_symmetric_unlike_the_shaders() {
    let world = &worlds()[0];
    let mut runs = world.runs.iter().filter(|r| r.height == 1);
    let run = runs.next().unwrap();
    assert!(runs.next().is_none());
    let p = &run.parameters;
    let camera = |lens| DepthCamera::new(run.width, 1, p[0], 1e-3, p[5], lens).unwrap();
    let (fov, pinhole) = (camera(Lens::Fov), camera(Lens::Pinhole));
    let depths = |c: &DepthCamera| c.surfaces_scene(&world.scene, &run.shot, 1).unwrap();
    let (bent, straight) = (depths(&fov), depths(&pinhole));
    let center = run.width / 2;
    let mut wrong = 0;
    for (i, row) in run.rows.iter().enumerate() {
        let source = if i < center { &straight } else { &bent };
        assert!((source[i].depth - row[0]).abs() < 1e-5, "{i}");
        wrong += usize::from((bent[i].depth - row[0]).abs() > 1e-3);
        let (a, b) = (fov.direction(i, 0), fov.direction(run.width - 1 - i, 0));
        let (a, b) = (a.unwrap(), b.unwrap());
        assert!((a - Vec3::new(b.x, -b.y, b.z)).norm() < 1e-15);
    }
    assert!(wrong >= 5, "{wrong}");
}
