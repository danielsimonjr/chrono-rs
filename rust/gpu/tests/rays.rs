//! The scenes and rays of the C++ tables on a GPU, against the f64 rays.
mod common;
#[path = "../../tests/common/rays.rs"]
mod table;
use chrono_gpu::{rays::Tracer, Error};
use chrono_rs::{
    assets::VisualChannels,
    camera::{DepthCamera, Label, Lens},
    lidar::{Beam, BeamShape, Lidar, Return, ReturnMode},
    math::{Frame, Quat, Vec3},
    radar::Radar,
    rays::{Geometry, Material, Mesh, Object, Scene, Shot},
    surface::TriangleMesh,
};
use std::{f64::consts::TAU, sync::Arc};
use table::{turned, World};

// A ray in f32 moves the hit point by this part of the largest coordinate,
// about 16 units in the last place.
const MOVE: f64 = 1e-6;
// The same movement as an angle of the sensor. A ray this close to an edge can
// hit either side of the edge.
const TURN: f64 = 2e-6;

fn worlds() -> Vec<World> {
    let text = include_str!("../../tests/optix-sensors.csv");
    table::read(text, true, |_, v| Material {
        lidar_intensity: v[0],
        radar_backscatter: v[1],
        label: Label {
            class_id: v[2] as u16,
            instance_id: v[3] as u16,
        },
        ..Material::default()
    })
}

/// Accepted rays, rays that needed a turned sensor, and the largest error in
/// units of the limit.
#[derive(Debug, Default)]
struct Tally {
    rays: usize,
    edges: usize,
    peak: f64,
}

impl Tally {
    /// Compare each result with the same item of the CPU images, one image for
    /// each turned shot. `error` takes the items of all images, the index of
    /// the one to compare, and returns more than one for a failure.
    fn compare<A: std::fmt::Debug, B: std::fmt::Debug + Copy>(
        &mut self,
        results: &[A],
        images: &[Vec<B>],
        error: impl Fn(&A, &[B], usize) -> f64,
    ) {
        assert_eq!(results.len(), images[0].len());
        let mut failures = Vec::new();
        for (i, a) in results.iter().enumerate() {
            let row: Vec<B> = images.iter().map(|image| image[i]).collect();
            self.rays += 1;
            let first = error(a, &row, 0);
            if first <= 1. {
                self.peak = self.peak.max(first);
            } else if (1..row.len()).any(|k| error(a, &row, k) <= 1.) {
                self.edges += 1;
            } else {
                failures.push(format!("{i}: {first:.3}, {a:?} for {:?}", row[0]));
            }
        }
        let some = failures.iter().take(5).cloned().collect::<Vec<_>>();
        let some = some.join("\n");
        let count = failures.len();
        assert!(failures.is_empty(), "{count} failures of {self:?}\n{some}");
    }
}

// The error in units of the limit: `floor`, and the largest change of the value
// when the sensor turns by TURN. A jump of the value at an edge does not count.
fn scaled(a: f64, values: &[f64], k: usize, floor: f64) -> f64 {
    let changes = values.iter().map(|v| (v - values[k]).abs());
    let change = changes.filter(|&c| c < 1e-3).fold(0., f64::max);
    (a - values[k]).abs() / (floor + change)
}

fn compare_lidar(
    tally: &mut Tally,
    tracer: &Tracer,
    scene: &Scene,
    shot: &Shot,
    lidar: &Lidar,
    beam: Beam,
) {
    let images: Vec<_> = (turned(shot, TURN).iter())
        .map(|shot| lidar.scan_scene(scene, shot, beam).unwrap())
        .collect();
    let returns = tracer.lidar(scene, shot, lidar, beam).unwrap();
    tally.compare(&returns, &images, |a, row, k| {
        if a.body != row[k].body {
            return f64::INFINITY;
        }
        let of = |f: fn(&Return) -> f64| -> Vec<f64> {
            let same = row
                .iter()
                .map(|r| if r.body == a.body { r } else { &row[k] });
            same.map(f).collect()
        };
        let range = scaled(a.range, &of(|r| r.range), k, MOVE * a.range.max(1.));
        range.max(scaled(a.intensity, &of(|r| r.intensity), k, MOVE))
    });
}

#[test]
fn shapes_from_inside_and_at_their_bounds() {
    let Some(gpu) = common::gpu() else { return };
    // Two triangles across the axis Z, and one across X that leaves half of its
    // bounds open.
    let [flat, wall] = [(Vec3::X, 2), (Vec3::Z, 1)].map(|(side, count)| {
        let corners = [(-1., -1.), (1., -1.), (1., 1.), (-1., 1.)];
        let vertices = corners.map(|(a, b)| a * side + b * Vec3::Y).to_vec();
        let panel = TriangleMesh::new(vertices, [[0, 1, 2], [0, 2, 3]][..count].to_vec()).unwrap();
        let panel = Mesh::with_channels(&panel, VisualChannels::default(), vec![]).unwrap();
        Arc::new(panel)
    });
    let shapes = [
        Geometry::Sphere { radius: 2. },
        Geometry::Box {
            half: Vec3::new(2., 1., 1.5),
        },
        Geometry::Cylinder {
            radius: 1.,
            half_height: 2.,
        },
        Geometry::Capsule {
            radius: 0.7,
            half_height: 1.5,
        },
        Geometry::Mesh {
            mesh: flat.clone(),
            scale: Vec3::new(3., 2., 1.),
        },
        Geometry::Mesh {
            mesh: wall.clone(),
            scale: Vec3::new(1., 2., 3.),
        },
    ];
    let lidar = Lidar::new(144, 37, TAU, -1.5, 1.5, 0.25, 50.).unwrap();
    // The surface along an axis, a surface seen from the side, and a sensor far
    // from the origin of the world.
    let far = Vec3::new(3e5, -2e5, 1e3);
    let mut tally = Tally::default();
    for (i, geometry) in shapes.into_iter().enumerate() {
        for center in [Vec3::ZERO, far] {
            let pose = Frame::new(center, Quat::IDENTITY);
            let object = Object::new(geometry.clone(), pose);
            // A surface behind the shape, for a sensor that ignores the shape.
            let mut backdrop = Object::new(Geometry::Sphere { radius: 30. }, pose);
            backdrop.body = Some(1);
            // A second mesh follows the first one in the buffers.
            let mut other = Object::new(
                Geometry::Mesh {
                    mesh: if i == 5 { &flat } else { &wall }.clone(),
                    scale: Vec3::splat(2.),
                },
                Frame::new(center + Vec3::new(1., 6., 1.), Quat::IDENTITY),
            );
            other.body = Some(2);
            let scene = Scene::new(vec![object, backdrop, other], vec![], [0.; 2]).unwrap();
            let tracer = Tracer::new(&gpu, &scene).unwrap();
            for place in [
                [0.; 3],
                [0.3, 0.2, 0.5],
                [-4., 0., 0.],
                [0.1, -0.2, 4.],
                [0., 3., 1.5],
            ] {
                let mut place = Vec3::new(place[0], place[1], place[2]);
                // Not inside the plane of a panel.
                if i == 4 && place.z == 0. {
                    place.z = 1.;
                }
                if i == 5 && place.x == 0. {
                    place.x = 1.;
                }
                let pose = Frame::new(center + place, Quat::IDENTITY);
                for ignore in [None, Some(0)] {
                    let shot = Shot::still(pose, 0., ignore);
                    compare_lidar(&mut tally, &tracer, &scene, &shot, &lidar, Beam::default());
                }
            }
        }
    }
    println!("{tally:?}");
    assert!(tally.edges * 200 <= tally.rays);
}

#[test]
fn an_exposure_inside_the_motion_of_an_object() {
    let Some(gpu) = common::gpu() else { return };
    let mut object = Object::new(
        Geometry::Sphere { radius: 1. },
        Frame::new(Vec3::new(4., -3., 0.), Quat::IDENTITY),
    );
    object.end.position.y = 3.;
    let scene = Scene::new(vec![object], vec![], [2., 3.]).unwrap();
    let tracer = Tracer::new(&gpu, &scene).unwrap();
    let mut shot = Shot::still(Frame::IDENTITY, 0., None);
    shot.time = [2.25, 2.75];
    let lidar = Lidar::new(400, 9, 2., -0.2, 0.2, 0., 20.).unwrap();
    let mut tally = Tally::default();
    compare_lidar(&mut tally, &tracer, &scene, &shot, &lidar, Beam::default());
    println!("{tally:?}");
}

#[test]
fn lidar_matches_the_cpu() {
    let Some(gpu) = common::gpu() else { return };
    let mut tally = Tally::default();
    for world in worlds() {
        let tracer = Tracer::new(&gpu, &world.scene).unwrap();
        for run in world.runs.iter().filter(|r| r.sensor < 2) {
            let p = &run.parameters;
            // Four times the resolution of the C++ image.
            let (width, height) = (4 * run.width, 4 * run.height);
            let far = p[4];
            let lidar = Lidar::new(width, height, p[0].min(TAU), p[1], p[2], p[3], far).unwrap();
            let beam = Beam {
                sample_radius: p[5] as usize,
                horizontal: p[7],
                vertical: p[8],
                shape: [BeamShape::Rectangular, BeamShape::Elliptical][p[6] as usize],
                mode: ReturnMode::Strongest,
                compiled_quirks: true,
            };
            compare_lidar(&mut tally, &tracer, &world.scene, &run.shot, &lidar, beam);
        }
    }
    println!("{tally:?}");
    assert!(tally.edges * 1000 <= tally.rays);
}

#[test]
fn radar_matches_the_cpu() {
    let Some(gpu) = common::gpu() else { return };
    let mut tally = Tally::default();
    for world in worlds() {
        let scene = &world.scene;
        let tracer = Tracer::new(&gpu, scene).unwrap();
        for run in world.runs.iter().filter(|r| r.sensor == 2) {
            let p = &run.parameters;
            let (width, height) = (4 * run.width, 4 * run.height);
            let radar = Radar::new(width, height, p[0], p[1], p[2], p[3]).unwrap();
            let velocity = Vec3::new(p[4], p[5], p[6]);
            let images: Vec<_> = (turned(&run.shot, TURN).iter())
                .map(|shot| radar.scan_scene(scene, shot, velocity).unwrap())
                .collect();
            let returns = tracer.radar(scene, &run.shot, &radar, velocity).unwrap();
            tally.compare(&returns, &images, |a, row, k| {
                let b = &row[k];
                if a.body != b.body {
                    return f64::INFINITY;
                }
                // The host computes the angles.
                assert_eq!((a.azimuth, a.elevation), (row[0].azimuth, row[0].elevation));
                let same = |r: &chrono_rs::radar::Return| r.body == a.body;
                let value = |f: fn(&chrono_rs::radar::Return) -> f64, floor: f64| {
                    let values: Vec<f64> =
                        row.iter().map(|r| f(if same(r) { r } else { b })).collect();
                    scaled(f(a), &values, k, floor)
                };
                let range = value(|r| r.range, MOVE * b.range.max(1.));
                // The largest spin is about 2 rad/s.
                let speed = value(|r| r.radial_speed, 2. * MOVE * b.range.max(1.));
                range.max(speed).max(value(|r| r.rcs, 2. * MOVE))
            });
        }
    }
    println!("{tally:?}");
    assert!(tally.edges * 1000 <= tally.rays);
}

#[test]
fn geometric_cameras_match_the_cpu() {
    let Some(gpu) = common::gpu() else { return };
    let mut tally = Tally::default();
    let mut labels = std::collections::BTreeSet::new();
    for world in worlds() {
        let scene = &world.scene;
        let tracer = Tracer::new(&gpu, scene).unwrap();
        for run in world.runs.iter().filter(|r| r.sensor == 3 && r.height > 1) {
            let p = &run.parameters;
            let lens = [Lens::Pinhole, Lens::Fov, Lens::Radial([p[2], p[3], p[4]])][p[1] as usize];
            let (width, height) = (4 * run.width, 4 * run.height);
            let camera = DepthCamera::new(width, height, p[0], 1e-3, 15., lens).unwrap();
            let images: Vec<_> = (turned(&run.shot, TURN).iter())
                .map(|shot| camera.surfaces_scene(scene, shot, 9).unwrap())
                .collect();
            let pixels = tracer.surfaces(scene, &run.shot, &camera, 9).unwrap();
            labels.extend(
                pixels
                    .iter()
                    .map(|q| (q.label.class_id, q.label.instance_id)),
            );
            tally.compare(&pixels, &images, |a, row, k| {
                let b = &row[k];
                if a.label != b.label {
                    return f64::INFINITY;
                }
                // Only the same surface shows how fast the values change.
                let same = row.iter().map(|q| if q.label == b.label { *q } else { *b });
                let row: Vec<_> = same.collect();
                let depths: Vec<f64> = row.iter().map(|q| q.depth).collect();
                let depth = scaled(a.depth, &depths, k, MOVE * b.depth.max(1.));
                let turn = |q: &chrono_rs::camera::SurfacePixel| (q.normal - b.normal).norm();
                let change = row
                    .iter()
                    .map(turn)
                    .fold(0., |m: f64, v| m.max(if v < 1e-3 { v } else { 0. }));
                depth.max((a.normal - b.normal).norm() / (2. * MOVE + change))
            });
        }
    }
    println!("{tally:?}");
    assert!(tally.edges * 1000 <= tally.rays);
    // The background and three materials.
    assert_eq!(labels.len(), 4);
}

// lidar_raygen.cu:61 and radar_raygen.cu:62 trace to 1.5 times the maximum
// distance. A wall between the two distances is seen, and one after them not.
#[test]
fn lidar_and_radar_trace_one_and_a_half_times_the_maximum_distance() {
    let Some(gpu) = common::gpu() else { return };
    let lidar = Lidar::new(1, 1, 0., 0., 0., 1e-3, 100.).unwrap();
    let radar = Radar::new(1, 1, 0., 0., 1e-3, 100.).unwrap();
    let shot = Shot::still(Frame::IDENTITY, 0., None);
    for (distance, seen) in [(80., true), (120., true), (149., true), (151., false)] {
        let pose = Frame::new(Vec3::new(distance + 1., 0., 0.), Quat::IDENTITY);
        let wall = Object::new(
            Geometry::Box {
                half: Vec3::new(1., 50., 50.),
            },
            pose,
        );
        let scene = Scene::new(vec![wall], vec![Material::default()], [0.; 2]).unwrap();
        let tracer = Tracer::new(&gpu, &scene).unwrap();
        let echo = tracer
            .lidar(&scene, &shot, &lidar, Beam::default())
            .unwrap()[0];
        let range = tracer.radar(&scene, &shot, &radar, Vec3::ZERO).unwrap()[0].range;
        for (sensor, r) in [("lidar", echo.range), ("radar", range)] {
            assert_eq!(r > 0., seen, "{sensor} at {distance}: {r}");
            assert!(
                !seen || (r - distance).abs() < MOVE * distance,
                "{sensor}: {r}"
            );
        }
    }
}

#[test]
fn an_empty_scene_and_invalid_input() {
    let Some(gpu) = common::gpu() else { return };
    let empty = Scene::new(vec![], vec![], [0.; 2]).unwrap();
    let tracer = Tracer::new(&gpu, &empty).unwrap();
    let lidar = Lidar::new(100, 3, 1., -0.1, 0.1, 0., 9.).unwrap();
    let mut shot = Shot::still(Default::default(), 0., None);
    let returns = tracer
        .lidar(&empty, &shot, &lidar, Beam::default())
        .unwrap();
    assert_eq!(returns.len(), 300);
    assert!(returns.iter().all(|r| r.range == 0. && r.body.is_none()));
    let camera = DepthCamera::new(9, 7, 1., 0.1, 9., Lens::Pinhole).unwrap();
    let pixels = tracer.surfaces(&empty, &shot, &camera, 0).unwrap();
    assert!(pixels
        .iter()
        .all(|q| q.depth == 9. && q.label == Label::default()));
    let radar = Radar::new(9, 7, 1., 1., 0.1, 9.).unwrap();
    let echoes = tracer.radar(&empty, &shot, &radar, Vec3::X).unwrap();
    assert!(echoes
        .iter()
        .all(|r| r.body.is_none() && r.velocity == Vec3::ZERO));
    assert!(echoes[0].azimuth != 0.);
    shot.end.position = f64::NAN * Vec3::X;
    let failed = tracer.lidar(&empty, &shot, &lidar, Beam::default());
    assert!(matches!(failed, Err(Error::InvalidInput(_))));
    // A scene with another number of objects needs its own tracer.
    let other = &worlds()[0].scene;
    let shot = Shot::still(Default::default(), 0., None);
    let failed = tracer.lidar(other, &shot, &lidar, Beam::default());
    assert!(matches!(failed, Err(Error::InvalidInput(_))));
}
