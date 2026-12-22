//! The colour cameras of OptiX, src/tests/rust/optix-camera.sh.
#[path = "common/rays.rs"]
mod table;
use chrono_rs::{
    camera::Lens,
    math::Vec3,
    rays::{
        Background, ColorCamera, ColorPixel, Hapke, Integrator, Light, Lighting, Material, Random,
        Reflectance, Texture, Textures,
    },
};
use std::sync::Arc;
use table::{turned, Run, World};

// The shaders use f32. An error of 2e-7 in the cosine N·H changes the highlight of
// the smoothest surface, with a roughness of 0.1, by 4 * 2e-7 / 0.1².
const COLOR: f64 = 1e-4;
// The rounding of a ray as an angle of the sensor.
const TURN: f64 = 3e-6;

const TEXT: &str = include_str!("optix-camera.csv");

struct Studio {
    world: World,
    lighting: Lighting,
}

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn rows(world: usize) -> Vec<(&'static str, Vec<f64>)> {
    let part = TEXT.split("w,").nth(world + 1).unwrap();
    part.lines()
        .skip(1)
        .map(|line| {
            let (tag, rest) = line.split_once(',').unwrap();
            (tag, rest.split(',').map(|v| v.parse().unwrap()).collect())
        })
        .collect()
}

fn textures(world: usize) -> Vec<Arc<Texture>> {
    (rows(world).iter())
        .filter(|(tag, _)| *tag == "x")
        .map(|(_, v)| {
            let bytes: Vec<u8> = v[2..].iter().map(|&b| b as u8).collect();
            let texels = bytes.as_chunks::<4>().0.to_vec();
            Arc::new(Texture::new(v[0] as usize, v[1] as usize, texels).unwrap())
        })
        .collect()
}

fn material(images: &[Arc<Texture>], bsdf: usize, v: &[f64]) -> Material {
    let image = |i: usize| images.get(v[i] as usize).filter(|_| v[i] >= 0.).cloned();
    Material {
        diffuse: vector(v),
        specular: vector(&v[3..]),
        emissive: vector(&v[6..]),
        emissive_power: v[9],
        opacity: v[10],
        roughness: v[11],
        metallic: v[12],
        specular_workflow: v[13] != 0.,
        reflectance: match bsdf {
            0 => Reflectance::Diffuse,
            1 => Reflectance::Specular,
            6 => Reflectance::Hapke(Hapke {
                albedo: v[17],
                shape: v[18],
                weight: v[19],
                opposition: v[20],
                opposition_width: v[21],
                filling: v[22],
                slope: v[23],
            }),
            _ => Reflectance::Principled,
        },
        texture_scale: [v[15], v[16]],
        textures: Textures {
            diffuse: image(24),
            normal: image(25),
            specular: image(26),
            metallic: image(27),
            roughness: image(28),
            opacity: image(29),
            weight: image(30),
        },
        ..Material::default()
    }
}

fn light(images: &[Arc<Texture>], v: &[f64]) -> Light {
    let (constant, position) = (v[1] != 0., vector(&v[2..]));
    let (color, range, rest) = (vector(&v[5..]), v[8], &v[9..]);
    match v[0] as usize {
        0 => Light::Point {
            position,
            color,
            range,
            constant,
        },
        2 => Light::Directional {
            color,
            elevation: rest[0],
            azimuth: rest[1],
        },
        1 => Light::Spot {
            position,
            color,
            range,
            constant,
            direction: vector(rest),
            falloff_start: rest[3],
            width: rest[4],
        },
        3 => Light::Rectangle {
            position,
            color,
            range,
            constant,
            length: vector(rest),
            width: vector(&rest[3..]),
        },
        4 => Light::Disk {
            position,
            color,
            range,
            constant,
            direction: vector(rest),
            radius: rest[3],
        },
        _ => Light::Environment {
            map: images[rest[0] as usize].clone(),
            scale: rest[1],
        },
    }
}

fn studios() -> Vec<Studio> {
    let images: Vec<_> = (0..TEXT.matches("w,").count()).map(textures).collect();
    let worlds = table::read(TEXT, true, |[world, index], v| {
        let changed = rows(world)
            .iter()
            .find(|(tag, h)| *tag == "h" && h[0] as usize == index)
            .map(|(_, h)| h[1]);
        material(&images[world], changed.unwrap_or(v[14]) as usize, v)
    });
    (worlds.into_iter().enumerate())
        .map(|(i, world)| {
            let rows = rows(i);
            let of = |tag| {
                rows.iter()
                    .filter(move |r| r.0 == tag)
                    .map(|r| r.1.as_slice())
            };
            let b = of("b").next().unwrap();
            let lighting = Lighting {
                lights: of("l").map(|v| light(&images[i], v)).collect(),
                ambient: vector(&b[8..]),
                background: match b[0] as usize {
                    0 => Background::Solid(vector(&b[1..])),
                    1 => Background::Gradient {
                        zenith: vector(&b[1..]),
                        horizon: vector(&b[4..]),
                    },
                    _ => Background::Map(images[i][b[7] as usize].clone()),
                },
                fog_color: vector(&b[11..]),
                fog_scattering: b[14],
                ..Lighting::default()
            };
            Studio { world, lighting }
        })
        .collect()
}

fn camera(run: &Run) -> ColorCamera {
    let p = &run.parameters;
    let lens = [Lens::Pinhole, Lens::Fov, Lens::Radial([p[2], p[3], p[4]])][p[1] as usize];
    let mut camera = ColorCamera::new(run.width, run.height, p[0], lens).unwrap();
    camera.factor = p[5] as usize;
    camera.gamma = p[6];
    camera.integrator = if p[7] == 0. {
        Integrator::Path
    } else {
        Integrator::Legacy
    };
    camera.indirect = p[8] != 0.;
    // phys_cam_raygen.cu ignores its parameter `use_fog`.
    camera.fog = p[9] != 0. || run.sensor == 7;
    camera
}

fn values(q: &ColorPixel) -> [f64; 10] {
    let (c, a, n) = (q.color, q.albedo, q.normal);
    [c.x, c.y, c.z, q.distance, a.x, a.y, a.z, n.x, n.y, n.z]
}

#[test]
fn images_match_the_shaders() {
    let mut failed = 0;
    for (i, Studio { world, lighting }) in studios().iter().enumerate() {
        for (j, run) in world.runs.iter().enumerate() {
            let camera = camera(run);
            let seed = run.parameters[10] as u32;
            let images: Vec<Vec<_>> = (turned(&run.shot, TURN).iter())
                .map(|shot| {
                    let image = camera.render(&world.scene, shot, lighting, seed).unwrap();
                    image.iter().map(values).collect()
                })
                .collect();
            // The largest error in units of the limit, and the rays at an edge.
            let (mut peak, mut edges, mut bad) = (0_f64, 0, Vec::new());
            for (k, row) in run.rows.iter().enumerate() {
                let error = |image: &Vec<[f64; 10]>| {
                    (0..10).fold(0_f64, |worst, c| {
                        // Sensor 6 has alpha in place of the distance.
                        if c == 3 && run.sensor == 6 {
                            return worst;
                        }
                        let v = image[k][c];
                        let changes = images.iter().map(|other| (other[k][c] - v).abs());
                        let change = changes.filter(|&d| d < 1e-2).fold(0., f64::max);
                        worst.max((v - row[c]).abs() / (COLOR * v.abs().max(1.) + change))
                    })
                };
                let first = error(&images[0]);
                if first <= 1. {
                    peak = peak.max(first);
                } else if images[1..].iter().any(|image| error(image) <= 1.) {
                    edges += 1;
                } else {
                    bad.push((k, first, images[0][k], row.clone()));
                }
            }
            println!(
                "world {i} run {j}: peak {peak:.3}, edges {edges}, bad {}",
                bad.len()
            );
            for (k, first, a, b) in bad.iter().take(3) {
                println!("  {k}: {first:.2}\n    {a:.6?}\n    {b:.6?}");
            }
            failed += bad.len();
        }
    }
    assert_eq!(failed, 0);
}

#[test]
fn the_same_seed_gives_the_same_image() {
    let Studio { world, lighting } = &studios()[1];
    let run = &world.runs[1];
    let camera = camera(run);
    let render = |seed| {
        camera
            .render(&world.scene, &run.shot, lighting, seed)
            .unwrap()
    };
    assert_eq!(render(3), render(3));
    assert_ne!(render(3), render(4));
    assert!(Random::new(3, 0).uniform() > 0.);
}
