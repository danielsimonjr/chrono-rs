// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Example scenes that show each part of the renderer. All back-ends draw them from equal
//! buffers, so their images can be compared.
use super::{
    scene::{Map, Shading},
    shapes::{self, Barrel, Segments},
    Camera, Lens, Light, Material, Object, Particle, Scene, Shape, Sun, Texture, View,
};
use crate::{
    color::{Color, Colormap},
    math::{Frame, Quat, Vec3},
};

/// Names of the scenes.
pub const NAMES: [&str; 6] = [
    "shapes",
    "shadows",
    "textures",
    "lines",
    "particles",
    "transparency",
];

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn at(x: f64, y: f64, z: f64) -> Frame {
    Frame::new(v(x, y, z), Quat::IDENTITY)
}

fn metal(color: Color, metallic: f32, roughness: f32) -> Material {
    Material {
        diffuse: color,
        metallic,
        roughness,
        ..Material::default()
    }
}

fn place(scene: &mut Scene, shape: Shape, material: usize, frame: Frame) -> Option<usize> {
    let object = scene.shape(shape, material)?;
    scene.add_object(Object { frame, ..object })
}

/// Pixels of a texture from a function of the texel.
fn texture(size: u32, srgb: bool, color: impl Fn(u32, u32) -> [u8; 4]) -> Option<Texture> {
    let texels = (0..size * size).flat_map(|k| color(k % size, k / size));
    Texture::new(size, size, texels.collect(), srgb)
}

/// Build a scene of [NAMES] and its view for an image of the given size.
pub fn build(name: &str, size: [u32; 2]) -> Option<(Scene, View)> {
    let mut s = Scene::default();
    let camera = |eye: Vec3, target: Vec3| Camera {
        eye,
        target,
        ..Camera::default()
    };
    let gray = Color::new(0.5, 0.5, 0.5);
    let view = match name {
        "shapes" => {
            let colors = [0.05, 0.2, 0.4, 0.6, 0.8, 0.95].map(|t| Colormap::Jet.sample(t));
            let list = [
                Shape::Box(v(0.9, 0.7, 0.8)),
                Shape::Sphere(0.45),
                Shape::Ellipsoid(v(0.45, 0.25, 0.5)),
                Shape::Cylinder {
                    radius: 0.4,
                    height: 0.8,
                },
                Shape::Capsule {
                    radius: 0.25,
                    height: 0.5,
                },
                Shape::Cone {
                    radius: 0.45,
                    height: 0.9,
                },
                Shape::RoundedBox {
                    lengths: v(0.9, 0.7, 0.8),
                    radius: 0.15,
                },
                Shape::RoundedCylinder {
                    radius: 0.4,
                    height: 0.8,
                    rim: 0.12,
                },
                Shape::Barrel(Barrel {
                    low: -0.4,
                    high: 0.4,
                    vertical: 0.7,
                    horizontal: 0.3,
                    offset: 0.15,
                }),
            ];
            for (i, shape) in list.into_iter().enumerate() {
                let color = colors[i % colors.len()];
                let material = metal(color, if i % 2 == 0 { 0. } else { 0.7 }, 0.45);
                let material = s.add_material(material)?;
                let (x, y) = ((i % 3) as f64 - 1., (i / 3) as f64 - 1.);
                let turn = Quat::from_axis_angle(v(1., 0.5, 0.2).normalized(), 0.3 * i as f64);
                place(
                    &mut s,
                    shape,
                    material,
                    Frame::new(v(1.4 * x, 1.4 * y, 0.), turn),
                )?;
            }
            View::new(camera(v(-3., -5.5, 4.2), Vec3::ZERO), size, Sun::default())
        }
        "shadows" => {
            let ground = s.add_material(metal(gray, 0., 0.9))?;
            place(
                &mut s,
                Shape::Box(v(40., 40., 0.2)),
                ground,
                at(0., 0., -0.1),
            )?;
            let red = s.add_material(metal(Color::new(0.75, 0.2, 0.15), 0., 0.5))?;
            let steel = s.add_material(metal(Color::new(0.7, 0.75, 0.8), 0.9, 0.35))?;
            for i in 0..5 {
                let x = i as f64 * 2.5 - 5.;
                let turn = Quat::from_axis_angle(Vec3::Z, 0.4 * i as f64);
                let frame = Frame::new(v(x, 0., 0.5), turn);
                place(&mut s, Shape::Box(v(0.8, 0.8, 1.)), red, frame)?;
                place(&mut s, Shape::Sphere(0.4), steel, at(x, -1.5, 1.4))?;
                let frame = at(x, 2., 0.75);
                let size = (0.3, 1.5);
                let column = Shape::Cylinder {
                    radius: size.0,
                    height: size.1,
                };
                place(&mut s, column, steel, frame)?;
            }
            let sun = Sun {
                shadows: true,
                ..Sun::default()
            };
            View::new(camera(v(-7., -9., 5.), v(0., 0., 0.5)), size, sun)
        }
        "textures" => {
            let checks = s.add_texture(texture(64, true, |x, y| {
                let on = (x / 8 + y / 8) % 2 == 0;
                if on {
                    [220, 220, 210, 255]
                } else {
                    [40, 80, (2 * x) as u8, 255]
                }
            })?)?;
            // Waves along both axes. The normal is the direction (r, g, b) * 2 - 1.
            let waves = s.add_texture(texture(64, false, |x, y| {
                let slope = |k: u32| (std::f64::consts::TAU * f64::from(k) / 16.).cos() * 0.45;
                let n = v(slope(x), slope(y), 1.).normalized();
                let byte = |c: f64| ((c + 1.) * 127.5).round() as u8;
                [byte(n.x), byte(n.y), byte(n.z), 255]
            })?)?;
            let glow = s.add_texture(texture(32, true, |x, y| {
                let d = (f64::from(x) - 15.5).hypot(f64::from(y) - 15.5);
                let on = u8::from((8. ..11.).contains(&d)) * 255;
                [on, on / 2, 0, 255]
            })?)?;
            let sky = s.add_texture(texture(128, true, |x, y| {
                let h = y as u8;
                let cloud = ((x / 16 + y / 8) % 4 == 0 && y < 60) as u8 * 30;
                [90 + h / 2 + cloud, 140 + h / 3 + cloud, 200 + cloud, 255]
            })?)?;
            let map = |list: &[(Map, usize)]| {
                let mut maps = [None; 7];
                for &(map, id) in list {
                    maps[map as usize] = Some(id);
                }
                maps
            };
            let dome = s.add_sky(&shapes::unit_sphere(60))?;
            // The C++ dims a sky dome by 0.9.
            let sky = s.add_material(Material {
                maps: map(&[(Map::Base, sky)]),
                brightness: 0.9,
                ..Material::unlit(Color::WHITE)
            })?;
            s.add_object(Object {
                casts_shadow: false,
                ..Object::new(dome, sky)
            })?;
            let ground = s.add_material(Material {
                maps: map(&[(Map::Base, checks)]),
                texture_scale: [8.; 2],
                ..metal(Color::WHITE, 0., 0.8)
            })?;
            place(
                &mut s,
                Shape::Box(v(30., 30., 0.1)),
                ground,
                at(0., 0., -0.8),
            )?;
            let bumps = s.add_material(Material {
                maps: map(&[(Map::Normal, waves)]),
                texture_scale: [4., 2.],
                ..metal(Color::new(0.8, 0.5, 0.2), 0.8, 0.35)
            })?;
            place(&mut s, Shape::Sphere(0.7), bumps, at(-1.6, 0., 0.))?;
            let die = s.add_material(Material {
                maps: map(&[(Map::Base, checks), (Map::Emissive, glow)]),
                emissive: Color::WHITE,
                ..metal(Color::WHITE, 0., 0.5)
            })?;
            let turn = Quat::from_axis_angle(Vec3::Z, 0.5);
            let frame = Frame::new(v(0.2, 0., -0.1), turn);
            place(&mut s, Shape::Box(v(1.1, 1.1, 1.1)), die, frame)?;
            let gloss = s.add_material(Material {
                shading: Shading::SpecularGlossiness,
                maps: map(&[(Map::Base, checks), (Map::Specular, checks)]),
                ..Material::default()
            })?;
            let column = Shape::Cylinder {
                radius: 0.5,
                height: 1.2,
            };
            place(&mut s, column, gloss, at(1.9, 0., -0.1))?;
            View::new(
                camera(v(0., -6., 1.8), v(0., 0., 0.2)),
                size,
                Sun::default(),
            )
        }
        "lines" => {
            let grid = s.add_material(Material::unlit(Color::new(0.4, 0.5, 0.6)))?;
            let mesh = s.add_lines(&shapes::grid([0.5; 2], [20; 2])?, &[])?;
            s.add_object(Object::new(mesh, grid))?;
            let axes = [
                Color::new(1., 0., 0.),
                Color::new(0., 1., 0.),
                Color::new(0., 0., 1.),
            ];
            let frame = s.add_lines(&shapes::unit_axes(), &axes.map(|c| [c; 2]))?;
            let wide = s.add_material(Material {
                line_width: 2.,
                ..Material::unlit(Color::WHITE)
            })?;
            s.add_object(Object::new(frame, wide))?;
            let shape = s.shape(Shape::Box(v(1.2, 1.2, 1.2)), wide)?;
            let solid = s.add_material(metal(gray, 0., 0.7))?;
            let turned = Frame::new(v(-1.8, 1., 0.7), Quat::from_axis_angle(Vec3::Z, 0.6));
            s.add_object(Object {
                frame: turned,
                material: solid,
                ..shape
            })?;
            let edges = s.add_wireframe(shape.mesh)?;
            let near = s.add_material(Material {
                line_width: 1.5,
                line_offset: 1e-3,
                ..Material::unlit(Color::new(0.1, 0.1, 0.1))
            })?;
            s.add_object(Object::new(edges, near).at(turned, shape.scale))?;
            // This frame shows through the box.
            s.add_object(Object {
                overlay: true,
                ..Object::new(frame, wide).at(turned, v(0.5, 0.5, 0.5))
            })?;
            let ball = s.shape(Shape::Sphere(0.6), wide)?;
            let wire = s.add_wireframe(ball.mesh)?;
            let orange = s.add_material(Material::unlit(Color::new(0.9, 0.4, 0.2)))?;
            s.add_object(Object::new(wire, orange).at(at(1.8, 1., 0.7), ball.scale))?;
            let spring = s.add_lines(&shapes::unit_spring(200, 8.), &[])?;
            let yellow = s.add_material(Material {
                line_width: 2.,
                ..Material::unlit(Color::new(0.9, 0.8, 0.2))
            })?;
            let up = Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
            let frame = Frame::new(v(0., -1.4, 0.8), up);
            s.add_object(Object::new(spring, yellow).at(frame, v(0.25, 1.4, 0.25)))?;
            // One line passes the camera and has to be clipped at the near plane.
            let long: Segments = vec![[v(1.2, -9., 1.), v(2.5, 4., 0.)]];
            let long = s.add_lines(&long, &[])?;
            s.add_object(Object::new(long, wide))?;
            View::new(
                camera(v(0.5, -6., 3.), v(0., 0., 0.4)),
                size,
                Sun::default(),
            )
        }
        "particles" => {
            let phong = s.add_material(Material {
                shading: Shading::Phong,
                specular: Color::new(0.4, 0.4, 0.4),
                shininess: 40.,
                ..Material::default()
            })?;
            let ball = s.shape(Shape::Sphere(0.11), phong)?;
            let ball = s.add_object(ball)?;
            let particles = (0..1000).map(|i| {
                let k = [i % 10, i / 10 % 10, i / 100];
                let p = k.map(|k| 0.25 * (f64::from(k) - 4.5));
                Particle {
                    frame: at(p[0], p[1], p[2]),
                    color: Colormap::Viridis.sample(f64::from(k[2]) / 9.),
                    visible: k.iter().sum::<i32>() < 22,
                }
            });
            s.set_particles(ball, particles.collect());
            let mut view = View::new(
                camera(v(4., 2.6, 3.4), v(0., 0., -0.1)),
                size,
                Sun::default(),
            );
            let white = [1.; 3];
            view.lights = vec![
                Light::Ambient {
                    color: white,
                    intensity: 0.05,
                },
                Light::Point {
                    color: [1., 0.8, 0.6],
                    intensity: 6.,
                    position: v(3., 0., 2.5),
                },
                Light::Spot {
                    color: [0.5, 0.7, 1.],
                    intensity: 12.,
                    position: v(0., 4., 1.),
                    direction: v(0., -1., -0.15).normalized(),
                    inner: 0.12,
                    outer: 0.25,
                },
            ];
            view
        }
        "transparency" => {
            let solid = s.add_material(metal(Color::new(0.2, 0.4, 0.8), 0., 0.4))?;
            place(&mut s, Shape::Sphere(0.5), solid, Frame::IDENTITY)?;
            for (i, (x, y)) in [(-0.9, -0.9), (0.9, -0.6), (0., -1.6), (0.3, 1.2)]
                .into_iter()
                .enumerate()
            {
                let color = Colormap::Jet.sample(i as f64 / 3.);
                let glass = s.add_material(Material {
                    opacity: 0.35 + 0.1 * i as f32,
                    ..metal(color, 0., 0.3)
                })?;
                place(&mut s, Shape::Box(v(0.9, 0.1, 1.2)), glass, at(x, y, 0.))?;
            }
            let mut view = View::new(camera(v(1.5, -5., 1.6), Vec3::ZERO), size, Sun::default());
            view.background = Color::new(0.85, 0.87, 0.9);
            view.camera.lens = Lens::Orthographic { height: 3.4 };
            view
        }
        _ => return None,
    };
    Some((s, view))
}
