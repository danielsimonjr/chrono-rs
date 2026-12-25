//! The scenes, lights and cameras of optix-camera.csv.
use super::table::{self, Run, World};
use chrono_rs::{
    camera::Lens,
    math::Vec3,
    rays::{
        Background, ColorCamera, Hapke, Integrator, Light, Lighting, Material, Reflectance,
        Texture, Textures,
    },
};
use std::sync::Arc;

const TEXT: &str = include_str!("../optix-camera.csv");

pub struct Studio {
    pub world: World,
    pub lighting: Lighting,
}

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn rows(text: &'static str, world: usize) -> Vec<(&'static str, Vec<f64>)> {
    let part = text.split("w,").nth(world + 1).unwrap();
    part.lines()
        .skip(1)
        .map(|line| {
            let (tag, rest) = line.split_once(',').unwrap();
            (tag, rest.split(',').map(|v| v.parse().unwrap()).collect())
        })
        .collect()
}

fn textures(text: &'static str, world: usize) -> Vec<Arc<Texture>> {
    (rows(text, world).iter())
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
            10 => Reflectance::VdbVol,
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

pub fn studios() -> Vec<Studio> {
    studios_of(TEXT)
}

/// The worlds of a table in the format of optix-camera.csv.
pub fn studios_of(text: &'static str) -> Vec<Studio> {
    let images: Vec<_> = (0..text.matches("w,").count())
        .map(|world| textures(text, world))
        .collect();
    let worlds = table::read(text, true, |[world, index], v| {
        let changed = rows(text, world)
            .iter()
            .find(|(tag, h)| *tag == "h" && h[0] as usize == index)
            .map(|(_, h)| h[1]);
        material(&images[world], changed.unwrap_or(v[14]) as usize, v)
    });
    (worlds.into_iter().enumerate())
        .map(|(i, world)| {
            let rows = rows(text, i);
            let of = |tag| {
                rows.iter()
                    .filter(move |r| r.0 == tag)
                    .map(|r| r.1.as_slice())
            };
            let b = of("b").next().unwrap();
            let default = Lighting::default();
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
                epsilon: of("e").next().map_or(default.epsilon, |e| e[0]),
                ..default
            };
            Studio { world, lighting }
        })
        .collect()
}

/// The camera of a run with `scale` times the resolution.
pub fn camera(run: &Run, scale: usize) -> ColorCamera {
    let p = &run.parameters;
    let lens = [Lens::Pinhole, Lens::Fov, Lens::Radial([p[2], p[3], p[4]])][p[1] as usize];
    let mut camera = ColorCamera::new(scale * run.width, scale * run.height, p[0], lens).unwrap();
    camera.factor = p[5] as usize;
    camera.gamma = p[6];
    // The order of the C++ enum: PATH, VOLUMETRIC, TRANSIENT, TIMEGATED, MITRANSIENT, LEGACY.
    camera.integrator = [
        Integrator::Path,
        Integrator::Volumetric,
        Integrator::Transient,
        Integrator::TimeGated,
        Integrator::MiTransient,
        Integrator::Legacy,
    ][p[7] as usize];
    camera.indirect = p[8] != 0.;
    // phys_cam_raygen.cu ignores its parameter `use_fog`.
    camera.fog = p[9] != 0.;
    camera.physical = run.sensor == 7;
    camera.compiled_quirks = true;
    camera
}
