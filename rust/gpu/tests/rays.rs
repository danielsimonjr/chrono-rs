//! The scenes and rays of the C++ tables on a GPU, against the f64 rays.
mod common;
#[path = "../../tests/common/rays.rs"]
mod table;
use chrono_gpu::{rays::Tracer, Error};
use chrono_rs::{
    assets::VisualChannels,
    lidar::{Beam, BeamShape, Lidar, Return, ReturnMode},
    math::{Frame, Quat, Vec3},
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
    table::read(text, true, |v| Material {
        lidar_intensity: v[0],
        radar_backscatter: v[1],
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

// The error in units of the limit: `floor`, and the change of the value when
// the sensor turns by TURN. A jump of the value at an edge does not count.
fn scaled(a: f64, values: &[f64], k: usize, floor: f64) -> f64 {
    let change = (values.iter()).fold(0_f64, |m, v| m.max((v - values[k]).abs()));
    let change = if change < 1e-3 { change } else { 0. };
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
            let far = 1.5 * p[4];
            let lidar = Lidar::new(width, height, p[0].min(TAU), p[1], p[2], p[3], far).unwrap();
            let beam = Beam {
                sample_radius: p[5] as usize,
                horizontal: p[7],
                vertical: p[8],
                shape: [BeamShape::Elliptical, BeamShape::Rectangular][p[6] as usize],
                mode: ReturnMode::Strongest,
            };
            compare_lidar(&mut tally, &tracer, &world.scene, &run.shot, &lidar, beam);
        }
    }
    println!("{tally:?}");
    assert!(tally.edges * 1000 <= tally.rays);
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
    shot.end.position = f64::NAN * Vec3::X;
    let failed = tracer.lidar(&empty, &shot, &lidar, Beam::default());
    assert!(matches!(failed, Err(Error::InvalidInput(_))));
    // A scene with another number of objects needs its own tracer.
    let other = &worlds()[0].scene;
    let shot = Shot::still(Default::default(), 0., None);
    let failed = tracer.lidar(other, &shot, &lidar, Beam::default());
    assert!(matches!(failed, Err(Error::InvalidInput(_))));
}
