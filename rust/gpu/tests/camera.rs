//! The colour camera on a GPU, against the f64 camera in the scenes of
//! optix-camera.csv.
mod common;
#[path = "../../tests/common/studio.rs"]
mod studio;
#[path = "../../tests/common/rays.rs"]
mod table;
use chrono_gpu::{rays::Tracer, Error, Gpu, Options};
use chrono_rs::{
    camera::Lens,
    math::{Frame, Quat, Vec3},
    rays::{
        Aperture, Background, ColorCamera, ColorPixel, Geometry, Lighting, Material, Object, Scene,
        Shot, Texture, Textures,
    },
};
use std::sync::Arc;
use studio::{camera, studios, studios_of, Studio};
use table::turned;

// The bound of rust/tests/optix_camera.rs: the rounding of N·H in the highlight of
// the smoothest surface, and the change of the f64 value when the sensor turns.
const COLOR: f64 = 1e-4;
const TURN: f64 = 3e-6;
// A larger change is a jump to another surface or light, which counts as an edge.
const JUMP: f64 = 1e-2;

fn values(q: &ColorPixel) -> [f64; 10] {
    let (c, a, n) = (q.color, q.albedo, q.normal);
    [c.x, c.y, c.z, q.distance, a.x, a.y, a.z, n.x, n.y, n.z]
}

#[test]
fn colors_match_the_cpu() {
    let Some(gpu) = common::gpu() else { return };
    let (mut pixels, mut edges, mut failed) = (0, 0, 0);
    // The GPU has the integrators that the shaders dispatch.
    let mut worlds = studios();
    worlds.extend(studios_of(include_str!("../../tests/optix-volume.csv")));
    for (i, Studio { world, lighting }) in worlds.iter().enumerate() {
        let tracer = Tracer::new(&gpu, &world.scene).unwrap();
        let dispatched = |run: &&table::Run| matches!(run.parameters[7] as u32, 0 | 5);
        // Each image also through a thin lens.
        let lens = Aperture {
            radius: 0.05,
            focal_distance: 3.,
        };
        let runs = world.runs.iter().filter(dispatched);
        for (j, (run, aperture)) in runs.flat_map(|r| [(r, None), (r, Some(lens))]).enumerate() {
            let mut camera = camera(run, 2);
            camera.aperture = aperture;
            let seed = run.parameters[10] as u32;
            let mut shots = turned(&run.shot, TURN);
            if aperture.is_some() {
                // The start on the aperture and the aim round once more. In the highlight of a
                // smooth surface TURN changes the f64 value by more than JUMP, so a smaller turn
                // measures how fast it changes there.
                shots.extend(turned(&run.shot, TURN / 10.));
            }
            let images: Vec<Vec<_>> = (shots.iter())
                .map(|shot| {
                    let image = camera.render(&world.scene, shot, lighting, seed).unwrap();
                    image.iter().map(values).collect()
                })
                .collect();
            let result = tracer
                .render(&world.scene, &run.shot, &camera, lighting, seed)
                .unwrap();
            let (mut peak, mut turns, mut bad) = (0_f64, 0, Vec::new());
            for (k, pixel) in result.iter().enumerate() {
                let row = values(pixel);
                let error = |image: &Vec<[f64; 10]>| {
                    (0..10).fold(0_f64, |worst, c| {
                        let v = image[k][c];
                        // A mirror image at a grazing angle divides by a small cosine. Its bright
                        // value changes smoothly, but by more than JUMP.
                        let size = v.abs().max(1.);
                        let changes = images.iter().map(|other| (other[k][c] - v).abs());
                        let change = changes.filter(|&d| d < JUMP * size).fold(0., f64::max);
                        worst.max((v - row[c]).abs() / (COLOR * size + change))
                    })
                };
                let first = error(&images[0]);
                if first <= 1. {
                    peak = peak.max(first);
                } else if images[1..].iter().any(|image| error(image) <= 1.) {
                    turns += 1;
                } else {
                    bad.push((k, first, images[0][k], row));
                }
            }
            println!(
                "world {i} run {j}: peak {peak:.3}, edges {turns}, bad {}",
                bad.len()
            );
            for (k, first, a, b) in bad.iter().take(3) {
                println!("  {k}: {first:.2}\n    {a:.6?}\n    {b:.6?}");
            }
            pixels += result.len();
            edges += turns;
            failed += bad.len();
        }
    }
    println!("{pixels} pixels, {edges} edges, {failed} failures");
    assert_eq!(failed, 0);
    assert!(edges * 1000 <= pixels);
}

#[test]
fn a_texture_covers_the_wall_of_a_low_cylinder() {
    let Some(gpu) = common::gpu() else { return };
    let texels = (0..64u8).map(|i| [4 * i, 255 - 3 * i, 8 * (i / 8), 255]);
    let material = Material {
        textures: Textures {
            diffuse: Texture::new(8, 8, texels.collect()).map(Arc::new),
            ..Textures::default()
        },
        ambient: Vec3::splat(1.),
        ..Material::default()
    };
    let cylinder = Geometry::Cylinder {
        radius: 1.,
        half_height: 0.1,
    };
    let object = Object::new(cylinder, Frame::IDENTITY);
    let scene = Scene::new(vec![object], vec![material], [0.; 2]).unwrap();
    let camera = ColorCamera::new(60, 12, 0.7, Lens::Pinhole).unwrap();
    let lighting = Lighting {
        ambient: Vec3::splat(1.),
        ..Lighting::default()
    };
    let shot = Shot::still(
        Frame::new(Vec3::new(-3., 0.2, 0.), Quat::IDENTITY),
        0.,
        None,
    );
    let expected = camera.render(&scene, &shot, &lighting, 1).unwrap();
    let image = (Tracer::new(&gpu, &scene).unwrap())
        .render(&scene, &shot, &camera, &lighting, 1)
        .unwrap();
    let (mut wall, mut colors) = (0, Vec::new());
    for (a, b) in expected.iter().zip(&image) {
        // Skip the rounding of a silhouette.
        if a.distance > 0. && b.distance > 0. {
            assert!((a.color - b.color).norm() < COLOR, "{a:?} {b:?}");
            colors.push(a.color.z);
            wall += 1;
        }
    }
    colors.sort_by(f64::total_cmp);
    assert!(wall > 150, "{wall}");
    // The rows of the texture from the bottom to the top of the wall.
    assert!(colors[wall - 1] - colors[0] > 0.1, "{colors:?}");
}

#[test]
fn an_empty_scene_shows_the_background() {
    let Some(gpu) = common::gpu() else { return };
    let empty = Scene::new(vec![], vec![], [0.; 2]).unwrap();
    let tracer = Tracer::new(&gpu, &empty).unwrap();
    let mut camera = ColorCamera::new(70, 3, 1., Lens::Pinhole).unwrap();
    camera.gamma = 2.;
    let mut lighting = Lighting {
        background: Background::Solid(Vec3::new(0.25, 1., 4.)),
        ..Lighting::default()
    };
    let shot = Shot::still(Default::default(), 0., None);
    let render = |camera: &ColorCamera, lighting: &Lighting| {
        tracer.render(&empty, &shot, camera, lighting, 1)
    };
    let image = render(&camera, &lighting).unwrap();
    assert_eq!(image.len(), 210);
    for pixel in image {
        assert!((pixel.color - Vec3::new(0.5, 1., 2.)).norm() < 1e-6 && pixel.distance == 0.);
    }
    lighting.max_depth = 10;
    assert!(matches!(
        render(&camera, &lighting),
        Err(Error::InvalidInput(_)) | Err(Error::TooLarge(_))
    ));
    lighting.max_depth = 9;
    camera.factor = 0;
    assert!(render(&camera, &lighting).is_err());
}

// A device that is gone fails each later image with an error and no panic.
#[test]
fn a_destroyed_device_returns_errors() {
    if common::gpu().is_none() {
        return;
    }
    let gpu = Gpu::new(Options::from_env().unwrap()).unwrap();
    let Studio { world, lighting } = &studios()[1];
    let run = &world.runs[0];
    let tracer = Tracer::new(&gpu, &world.scene).unwrap();
    let camera = camera(run, 1);
    let seed = run.parameters[10] as u32;
    assert!(tracer
        .render(&world.scene, &run.shot, &camera, lighting, seed)
        .is_ok());
    gpu.device().destroy();
    for _ in 0..2 {
        let result = tracer.render(&world.scene, &run.shot, &camera, lighting, seed);
        assert!(
            matches!(result, Err(Error::Lost(_) | Error::Validation(_))),
            "{result:?}"
        );
    }
}
