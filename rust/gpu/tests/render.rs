//! Images and shader functions of the renderer against C++ Vulkan frames, the C++ shaders and
//! analytic images.
mod common;
#[path = "../../tests/common/vsg_models.rs"]
mod models;

use chrono_gpu::{
    render::{Frame, Renderer, Settings, SOURCE},
    wgpu, Error, Gpu,
};
use chrono_rs::{
    assets::vsg,
    color::Color,
    math::{Frame as Pose, Quat, Vec3},
    render::{
        gallery,
        scene::{Map, Shading, MATERIAL_FLOATS},
        shapes::{self, Geometry},
        view::{srgb_to_linear, VIEW_FLOATS},
        Camera, Lens, Light, Material, Object, Scene, Shape, Sun, Texture, View,
    },
};
use common::gpu;

/// Shaders without light and an image without sRGB conversion, as in vsg-offscreen.cpp.
const PLAIN: Settings = Settings {
    srgb: false,
    samples: 1,
};

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn at(x: f64, y: f64, z: f64) -> Pose {
    Pose::new(v(x, y, z), Quat::IDENTITY)
}

fn view(camera: Camera, size: [u32; 2]) -> View {
    View::new(camera, size, Sun::default())
}

/// Compare with packed RGBA8 values. Return the number of pixels that differ by more than one.
fn differences(actual: &Frame, expected: &[u32], within: u8) -> usize {
    assert_eq!(actual.rgba.len(), 4 * expected.len());
    let pixels = actual.rgba.as_chunks::<4>().0.iter().zip(expected);
    pixels
        .filter(|(a, b)| {
            let b = b.to_le_bytes();
            a.iter().zip(b).any(|(a, b)| a.abs_diff(b) > within)
        })
        .count()
}

fn unlit(decode: bool, camera: Camera) -> View {
    let mut view = view(camera, [32, 16]);
    view.lights.clear();
    view.background = Color::BLACK;
    view.decode = decode;
    view
}

/// The camera of vsg-offscreen.cpp: world X and Y with negative Y at the top.
fn flat(half_extent: f64) -> View {
    let camera = Camera {
        eye: v(0., 0., -10.),
        target: Vec3::ZERO,
        up: -Vec3::Y,
        lens: Lens::Orthographic {
            height: half_extent,
        },
        near: 1.,
        far: 100.,
    };
    unlit(false, camera)
}

/// The buffers of the CPU scene in a renderer. The flat C++ frames show 2 by 2 units in an image
/// of 32 by 16 pixels. Their pixels are not square, so FLAT puts each instance into its own mesh
/// with half the height.
struct Replay {
    renderer: Renderer,
    objects: Vec<usize>,
    flat: bool,
}

impl Replay {
    fn new(gpu: &Gpu, scene: &vsg::Scene, flat: bool) -> Self {
        let mut display = Scene::default();
        let material = display.add_material(Material::unlit(Color::WHITE)).unwrap();
        let objects = if flat {
            let add = |draw: &vsg::Draw| {
                let mesh = display
                    .add_geometry(&Self::squeeze(scene, draw), &[])
                    .unwrap();
                display.add_object(Object {
                    double_sided: true,
                    ..Object::new(mesh, material)
                })
            };
            scene.draws().iter().map(add).collect::<Option<_>>()
        } else {
            display.add_vsg(scene, material)
        };
        Self {
            renderer: Renderer::new(gpu, display, PLAIN).unwrap(),
            objects: objects.unwrap(),
            flat,
        }
    }

    fn squeeze(scene: &vsg::Scene, draw: &vsg::Draw) -> Geometry {
        let b = &scene.buffers()[draw.buffer];
        let place = |p: &[f32; 3]| {
            let [x, y, z] = p.map(f64::from);
            let p = draw.frame().transform_point(v(x, y, z));
            [p.x as f32, (0.5 * p.y) as f32, p.z as f32]
        };
        Geometry {
            positions: b.attributes.positions.iter().map(place).collect(),
            normals: b.attributes.normals.clone(),
            uv: b.uv.clone(),
            indices: b.indices.clone(),
        }
    }

    fn render(&mut self, scene: &vsg::Scene, view: &View) -> Frame {
        let display = self.renderer.scene_mut();
        if self.flat {
            for (draw, &object) in scene.draws().iter().zip(&self.objects) {
                let g = Self::squeeze(scene, draw);
                let mesh = display.objects()[object].mesh;
                let colors = &scene.buffers()[draw.buffer].attributes.colors;
                assert!(display.update_geometry(mesh, &g.positions, &g.normals, colors));
                assert!(display.set_visible(object, draw.visible));
            }
        } else {
            assert!(display.update_vsg(scene, &self.objects));
        }
        self.renderer.render(view).unwrap()
    }
}

/// The clear color of the C++ frames has the alpha value zero.
fn clear_alpha(frame: &mut Frame) {
    for (pixel, depth) in frame
        .rgba
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .zip(&frame.depth)
    {
        if *depth == 0. {
            pixel[3] = 0;
        }
    }
}

#[test]
fn vulkan_offscreen_frames() {
    let Some(gpu) = gpu() else { return };
    let mut model = models::offscreen();
    let mut scene = vsg::Scene::bind(&model, &models::TAGS).unwrap();
    let mut replay = Replay::new(&gpu, &scene, true);
    let mut total = 0;
    for (i, line) in include_str!("../../tests/vsg-offscreen.csv")
        .lines()
        .enumerate()
    {
        models::offscreen_step(i, &mut model, &mut scene);
        let row: Vec<u32> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let mut frame = replay.render(&scene, &flat(1.));
        clear_alpha(&mut frame);
        let count = differences(&frame, &row[4..], 1);
        println!("offscreen frame {i}: {count} of 512 pixels differ by more than 1");
        total += count;
    }
    assert_eq!(total, 0);
}

#[test]
fn vulkan_wave_frames() {
    let Some(gpu) = gpu() else { return };
    let (mut model, id) = models::wave();
    let mut scene = vsg::Scene::bind(&model, &[(0, true)]).unwrap();
    let mut replay = Replay::new(&gpu, &scene, true);
    let mut total = 0;
    for (i, line) in include_str!("../../tests/vsg-wave-pixels.csv")
        .lines()
        .enumerate()
    {
        let (time, rest) = line.split_once(',').unwrap();
        models::wave_step(time.parse().unwrap(), &mut model, id);
        assert!(scene.update(&model, Pose::IDENTITY));
        let row: Vec<u32> = rest.split(',').map(|v| v.parse().unwrap()).collect();
        let frame = replay.render(&scene, &flat(5.));
        let count = differences(&frame, &row[1..], 1);
        println!("wave frame {i}: {count} of 512 pixels differ by more than 1");
        total += count;
    }
    assert_eq!(total, 0);
}

#[test]
fn vulkan_perspective_frames_with_depth() {
    let Some(gpu) = gpu() else { return };
    let mut total = 0;
    let mut largest = 0f64;
    for (i, line) in include_str!("../../tests/vsg-perspective.csv")
        .lines()
        .enumerate()
    {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let (mut scene, camera) = models::perspective(i);
        for j in 0..4 {
            let tag = scene.draws()[j].tag;
            scene.set_visible(tag, row[1 + j] != 0.);
        }
        let camera = Camera {
            eye: camera.eye,
            target: camera.target,
            up: camera.up,
            lens: Lens::Perspective {
                fov_y_deg: camera.fov_y_deg,
            },
            near: camera.near,
            far: camera.far,
        };
        let mut replay = Replay::new(&gpu, &scene, false);
        let mut frame = replay.render(&scene, &unlit(false, camera));
        clear_alpha(&mut frame);
        let colors: Vec<u32> = row[5..517].iter().map(|&v| v as u32).collect();
        let count = differences(&frame, &colors, 1);
        // A GPU moves each vertex to a grid of 1/256 pixel and Vulkan does not define the
        // rounding, so a vertex moves by less than one step on each axis. That changes the depth
        // by the slope of the surface. llvmpipe, which made the reference, keeps the exact
        // vertices for the depth. The smaller difference to the two neighbors on an axis is the
        // slope, because the other can belong to another surface. The background has no slope.
        let depth = &row[517..];
        let mut edges = 0;
        for (k, (a, b)) in frame.depth.iter().zip(depth).enumerate() {
            let (x, y) = (k % 32, k / 32);
            let slope = |before: Option<usize>, after: Option<usize>| {
                let step = |n: Option<usize>| {
                    n.filter(|&n| depth[n] > 0.)
                        .map_or(f64::INFINITY, |n| (depth[n] - b).abs())
                };
                step(before).min(step(after))
            };
            let slope = slope((x > 0).then(|| k - 1), (x < 31).then_some(k + 1))
                + slope((y > 0).then(|| k - 32), (y < 15).then_some(k + 32));
            let error = (f64::from(*a) - b).abs();
            largest = largest.max(error);
            if error > 5e-7 + slope / 256. {
                edges += 1;
                println!(
                    "  pixel {x} {y}: depth {a} for {b}, slope {slope:e}, {:e}",
                    error / slope
                );
            }
        }
        println!("perspective frame {i}: {count} colors and {edges} depths of 512 differ");
        total += count + edges;
    }
    println!("largest depth difference {largest:e}");
    assert_eq!(total, 0);
}

const ENTRY: &str = "
struct Case {
    color: vec4f, position: vec4f, normal: vec4f,
    texels: Texels,
    q1: vec4f, q2: vec4f, st: vec4f,
}
@group(2) @binding(0) var<storage, read> test_case: Case;
@group(2) @binding(1) var<storage, read_write> test_result: vec4f;
@compute @workgroup_size(1)
fn evaluate() {
    let c = test_case;
    let d = Derivatives(c.q1.xyz, c.q2.xyz, c.st.xy, c.st.zw);
    test_result = surface_color(c.color, c.position.xyz, c.normal.xyz, c.position.w != 0., c.texels, d);
    if (opacity(c.color, c.texels) < material.surface.z) {
        test_result = vec4f(0., 0., 0., -1.);
    }
}
";

/// The functions of the fragment shader against chronoPbrShader.frag and standard_phong.frag,
/// which vsg-shading.sh compiles as C++.
#[test]
fn shader_functions_match_the_cpp_shaders() {
    let Some(gpu) = gpu() else { return };
    let source: String = format!("{SOURCE}{ENTRY}");
    let device = gpu.device();
    let pipeline = gpu
        .scope(|| {
            let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
                label: None,
                source: wgpu::ShaderSource::Wgsl(source.into()),
            });
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: None,
                layout: None,
                module: &module,
                entry_point: Some("evaluate"),
                compilation_options: Default::default(),
                cache: None,
            })
        })
        .unwrap();
    let comparison = device.create_sampler(&wgpu::SamplerDescriptor {
        compare: Some(wgpu::CompareFunction::Greater),
        ..Default::default()
    });
    let mut worst = [0f32; 5];
    let mut discarded = 0;
    let mut rows = 0;
    for line in include_str!("vsg-shading.csv").lines() {
        let row: Vec<f32> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 192);
        let set = row[0] as usize;
        let mut view = vec![0.; VIEW_FLOATS];
        view[35] = 1.;
        view[48..168].copy_from_slice(&row[65..185]);
        let mut material = vec![0.; MATERIAL_FLOATS];
        material[..20].copy_from_slice(&row[12..32]);
        material[20..24].copy_from_slice(&row[32..36]);
        material[24..27].fill(1.);
        let bit = |map: Map| 1 << map as u32;
        let maps = [Map::Base, Map::Normal, Map::Occlusion, Map::Emissive].map(bit);
        let maps: u32 = maps.iter().sum();
        let (bits, model) = match set {
            0 => (0, Shading::Physical),
            1 => (maps | bit(Map::MetalRough), Shading::Physical),
            2 => (maps | bit(Map::Specular), Shading::SpecularGlossiness),
            3 => (0, Shading::SpecularGlossiness),
            _ => (maps | bit(Map::Specular), Shading::Phong),
        };
        for (value, flag) in material[28..].iter_mut().zip([bits, model as u32, 1]) {
            *value = f32::from_bits(flag);
        }
        let mut case = vec![1.; 13 * 4];
        case[..4].copy_from_slice(&row[8..12]);
        case[4..7].copy_from_slice(&row[2..5]);
        case[7] = row[1];
        case[8..11].copy_from_slice(&row[5..8]);
        if bits != 0 {
            case[12..20].copy_from_slice(&row[36..44]);
            case[20] = row[44];
            case[24..27].copy_from_slice(&row[45..48]);
            if bits & bit(Map::Specular) != 0 {
                case[28..32].copy_from_slice(&row[48..52]);
            }
            if bits & bit(Map::MetalRough) != 0 {
                case[32..35].copy_from_slice(&row[52..55]);
            }
        }
        case[40..43].copy_from_slice(&row[55..58]);
        case[44..47].copy_from_slice(&row[58..61]);
        case[48..52].copy_from_slice(&row[61..65]);

        // Two shadow maps of one texel hold the depths of this row.
        let maps = device.create_texture(&wgpu::TextureDescriptor {
            label: None,
            size: wgpu::Extent3d {
                width: 1,
                height: 1,
                depth_or_array_layers: 2,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let array = maps.create_view(&wgpu::TextureViewDescriptor {
            dimension: Some(wgpu::TextureViewDimension::D2Array),
            ..Default::default()
        });
        let usage = wgpu::BufferUsages::COPY_DST;
        let uniform = |data: &[f32]| {
            let size = 4 * data.len() as u64;
            let buffer = gpu
                .buffer(size, usage | wgpu::BufferUsages::UNIFORM)
                .unwrap();
            gpu.write(&buffer, 0, data).unwrap();
            buffer
        };
        let (view, material) = (uniform(&view), uniform(&material));
        let case = gpu.upload(&case).unwrap();
        let output = gpu
            .buffer(
                16,
                wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
            )
            .unwrap();
        let readback = gpu
            .buffer(16, usage | wgpu::BufferUsages::MAP_READ)
            .unwrap();
        let group = |index: u32, entries: &[wgpu::BindGroupEntry]| {
            gpu.scope(|| {
                device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: None,
                    layout: &pipeline.get_bind_group_layout(index),
                    entries,
                })
            })
            .unwrap()
        };
        let entry = |binding, resource| wgpu::BindGroupEntry { binding, resource };
        let groups = [
            group(
                0,
                &[
                    entry(0, view.as_entire_binding()),
                    entry(1, wgpu::BindingResource::TextureView(&array)),
                    entry(2, wgpu::BindingResource::Sampler(&comparison)),
                ],
            ),
            group(1, &[entry(0, material.as_entire_binding())]),
            group(
                2,
                &[
                    entry(0, case.as_entire_binding()),
                    entry(1, output.as_entire_binding()),
                ],
            ),
        ];
        // Submit the depth-only clears before the compute dispatch so software
        // Vulkan (Mesa 23.2 lavapipe) flushes both shadow layers before sampling.
        gpu.submit(|encoder| {
            for (layer, &depth) in row[185..187].iter().enumerate() {
                let view = maps.create_view(&wgpu::TextureViewDescriptor {
                    dimension: Some(wgpu::TextureViewDimension::D2),
                    base_array_layer: layer as u32,
                    array_layer_count: Some(1),
                    ..Default::default()
                });
                encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                        view: &view,
                        depth_ops: Some(wgpu::Operations {
                            load: wgpu::LoadOp::Clear(depth),
                            store: wgpu::StoreOp::Store,
                        }),
                        stencil_ops: None,
                    }),
                    ..Default::default()
                });
            }
        })
        .unwrap();
        gpu.submit(|encoder| {
            let mut pass = encoder.begin_compute_pass(&Default::default());
            pass.set_pipeline(&pipeline);
            for (i, group) in groups.iter().enumerate() {
                pass.set_bind_group(i as u32, group, &[]);
            }
            pass.dispatch_workgroups(1, 1, 1);
            drop(pass);
            encoder.copy_buffer_to_buffer(&output, 0, &readback, 0, 16);
        })
        .unwrap();
        let result = gpu.read(&readback, 4).unwrap();
        rows += 1;
        if row[187] != 0. {
            discarded += 1;
            assert_eq!(result[3], -1., "row {rows} is not discarded");
            continue;
        }
        for (c, (a, b)) in result.iter().zip(&row[188..]).enumerate() {
            let error = (a - b).abs() / b.abs().max(1.);
            worst[set] = worst[set].max(error);
            assert!(error < 2e-4, "row {rows} set {set} channel {c}: {a} {b}");
        }
    }
    println!("{rows} rows, {discarded} discarded, largest relative error of each set {worst:?}");
    assert!(rows == 200 && discarded > 0);
}

/// The outline of a sphere under perspective. Pixels within 0.1 of the outline are not decided.
#[test]
fn sphere_outline_depth_and_shading() {
    let Some(gpu) = gpu() else { return };
    let mut scene = Scene::default();
    let material = Material {
        shading: Shading::Phong,
        shininess: 0.,
        ..Material::default()
    };
    let material = scene.add_material(material).unwrap();
    // The chord error of 512 divisions is 2e-5 of the radius.
    let mesh = scene.add_geometry(&shapes::unit_sphere(512), &[]).unwrap();
    let (center, radius) = (v(0.3, -0.2, 0.1), 0.8);
    let object =
        Object::new(mesh, material).at(at(center.x, center.y, center.z), v(radius, radius, radius));
    scene.add_object(object).unwrap();
    let camera = Camera {
        eye: v(3., -2., 1.5),
        ..Camera::default()
    };
    let size = [320, 240];
    let mut view = view(camera, size);
    let sun = v(-0.6, 0.64, -0.48);
    view.lights = vec![Light::Directional {
        color: [1.; 3],
        intensity: 1.,
        direction: sun,
        shadows: false,
    }];
    view.background = Color::BLACK;
    let mut renderer = Renderer::new(&gpu, scene, PLAIN).unwrap();
    let frame = renderer.render(&view).unwrap();
    let (mut near_edge, mut largest_color, mut largest_depth) = (0, 0f64, 0f64);
    for (k, pixel) in frame.rgba.as_chunks::<4>().0.iter().enumerate() {
        let xy = [
            (k as u32 % size[0]) as f64 + 0.5,
            (k as u32 / size[0]) as f64 + 0.5,
        ];
        let hit = |xy: [f64; 2]| {
            let (o, d) = camera.ray(xy, size).unwrap();
            let b = (center - o).dot(d);
            let gap = b * b - (center - o).norm().powi(2) + radius * radius;
            (gap >= 0.).then(|| o + d * (b - gap.sqrt()))
        };
        let inside = hit(xy).is_some();
        let around = [[0.1, 0.], [-0.1, 0.], [0., 0.1], [0., -0.1]];
        if around
            .iter()
            .any(|d| hit([xy[0] + d[0], xy[1] + d[1]]).is_some() != inside)
        {
            near_edge += 1;
            continue;
        }
        assert_eq!(frame.depth[k] > 0., inside, "pixel {xy:?}");
        if let Some(p) = hit(xy) {
            let n = (p - center) / radius;
            let expected = (-sun.dot(n)).max(0.) * 255.;
            largest_color = largest_color.max((f64::from(pixel[0]) - expected).abs());
            // The point that the depth value gives has the distance r from the center.
            let depth = 0.05 * 500. / (f64::from(frame.depth[k]) * 499.95 + 0.05);
            let (o, d) = camera.ray(xy, size).unwrap();
            let q = o + d * (depth / d.dot(camera.axes().unwrap()[2]));
            largest_depth = largest_depth.max(((q - center).norm() - radius).abs());
        }
    }
    // The facets span pi / 256 in both directions. Their centers are r (pi / 256)^2 / 4 = 3.0e-5 m
    // inside the sphere. Half a step of the vertex grid is 1/512 pixel on each axis, which is
    // sqrt(2) times 2.3e-5 m at a distance of 4 m.
    println!(
        "sphere: {near_edge} edge pixels, color {largest_color:.3}/255, surface {largest_depth:e} m"
    );
    assert!(near_edge < 120 && largest_color < 1.1 && largest_depth < 6.2e-5);
}

/// Each visible face of a box has one color, the cosine of its true normal, also for an uneven
/// scale. The C++ vertex shader tilts the normals of a cone or ellipsoid under such a scale.
#[test]
fn box_and_ellipsoid_normals() {
    let Some(gpu) = gpu() else { return };
    let mut scene = Scene::default();
    let phong = Material {
        shading: Shading::Phong,
        shininess: 0.,
        ..Material::default()
    };
    let material = scene.add_material(phong).unwrap();
    let object = scene.shape(Shape::Box(v(1., 2., 0.5)), material).unwrap();
    scene.add_object(object).unwrap();
    let mesh = scene.add_geometry(&shapes::unit_sphere(512), &[]).unwrap();
    let axes = v(0.4, 1.2, 0.7);
    let place = v(0., 0., 3.);
    let object = Object::new(mesh, material).at(at(0., 0., 3.), axes);
    scene.add_object(object).unwrap();
    let sun = v(-0.36, 0.48, -0.8);
    let light = Light::Directional {
        color: [1.; 3],
        intensity: 1.,
        direction: sun,
        shadows: false,
    };
    let mut renderer = Renderer::new(&gpu, scene, PLAIN).unwrap();
    let mut shot = |target: Vec3| {
        let camera = Camera {
            eye: target + v(6., -4., 3.),
            target,
            lens: Lens::Perspective { fov_y_deg: 30. },
            ..Camera::default()
        };
        let mut view = view(camera, [200, 200]);
        view.lights = vec![light];
        view.background = Color::BLACK;
        (camera, renderer.render(&view).unwrap())
    };
    let (camera, frame) = shot(Vec3::ZERO);
    for (point, normal) in [
        (v(0.5, 0.3, 0.1), Vec3::X),
        (v(0.2, -1., 0.1), -Vec3::Y),
        (v(0.1, 0.2, 0.25), Vec3::Z),
    ] {
        let ([x, y], _) = camera.project(point, [200, 200]).unwrap();
        let k = y as usize * 200 + x as usize;
        let expected = (-sun.dot(normal)).max(0.) * 255.;
        let actual = f64::from(frame.rgba[4 * k]);
        println!("box face {normal:?}: {actual} for {expected:.1}");
        assert!((actual - expected).abs() <= 1.);
    }
    let (camera, frame) = shot(place);
    let mut largest = 0f64;
    for k in 0..frame.depth.len() {
        if frame.depth[k] == 0. {
            continue;
        }
        let xy = [(k % 200) as f64 + 0.5, (k / 200) as f64 + 0.5];
        let (o, d) = camera.ray(xy, [200, 200]).unwrap();
        let scale = |p: Vec3| v(p.x / axes.x, p.y / axes.y, p.z / axes.z);
        let (o, d) = (scale(o - place), scale(d));
        let (a, b, c) = (d.dot(d), o.dot(d), o.dot(o) - 1.);
        let gap = b * b - a * c;
        if gap < 0.02 * a {
            continue;
        }
        let n = scale(o + d * ((-b - gap.sqrt()) / a)).normalized();
        let expected = (-sun.dot(n)).max(0.) * 255.;
        largest = largest.max((f64::from(frame.rgba[4 * k]) - expected).abs());
    }
    println!("ellipsoid: {largest:.3}/255");
    assert!(largest < 1.6);
}

/// A plate above the ground casts a shadow with straight edges at known places.
#[test]
fn shadow_edge() {
    let Some(gpu) = gpu() else { return };
    let mut scene = Scene::default();
    let phong = Material {
        shading: Shading::Phong,
        shininess: 0.,
        ..Material::default()
    };
    let material = scene.add_material(phong).unwrap();
    let ground = scene.shape(Shape::Box(v(12., 12., 1.)), material).unwrap();
    scene
        .add_object(ground.at(at(0., 0., -0.5), ground.scale))
        .unwrap();
    let plate = scene.shape(Shape::Box(v(2., 1., 0.1)), material).unwrap();
    scene
        .add_object(plate.at(at(0., 0., 1.05), plate.scale))
        .unwrap();
    let camera = Camera {
        eye: v(1., -9., 7.),
        target: v(1., 0.5, 0.),
        lens: Lens::Perspective { fov_y_deg: 35. },
        ..Camera::default()
    };
    let size = [400, 300];
    let mut view = view(camera, size);
    let sun = v(1., 0.5, -1.).normalized();
    view.lights = vec![Light::Directional {
        color: [1.; 3],
        intensity: 1.,
        direction: sun,
        shadows: true,
    }];
    view.background = Color::BLACK;
    let mut renderer = Renderer::new(&gpu, scene, PLAIN).unwrap();
    let frame = renderer.render(&view).unwrap();
    // The shadow of the plate between z = 1 and z = 1.1 on the ground: the box moves by z times
    // (1, 0.5). Take pixels away from its edges.
    let lit = (-sun.z * 255.).round();
    let (mut shade, mut light, mut wrong, mut band) = (0, 0, 0, 0);
    for k in 0..frame.depth.len() {
        let xy = [(k % 400) as f64 + 0.5, (k / 400) as f64 + 0.5];
        let (o, d) = camera.ray(xy, size).unwrap();
        let p = o + d * (-o.z / d.z);
        if d.z >= 0. || p.x.abs() > 5.9 || p.y.abs() > 5.9 {
            continue;
        }
        // Skip pixels that show the plate.
        let depth = camera.project(p, size).unwrap().1;
        let expected = 0.05 * (500. - depth) / (depth * 499.95);
        if (f64::from(frame.depth[k]) - expected).abs() > 1e-5 {
            continue;
        }
        let inside = |grow: f64| {
            let z = [1., 1.1];
            // The hull of the shadows of the lower and the upper face.
            z.iter()
                .any(|z| (p.x - z).abs() <= 1. + grow && (p.y - 0.5 * z).abs() <= 0.5 + grow)
        };
        let actual = f64::from(frame.rgba[4 * k]);
        if inside(-0.03) {
            shade += 1;
            wrong += usize::from(actual != 0.);
        } else if !inside(0.05) {
            light += 1;
            wrong += usize::from((actual - lit).abs() > 1.);
        } else {
            band += 1;
        }
    }
    println!("shadow: {shade} dark, {light} lit, {band} near the edge, {wrong} wrong");
    assert!(shade > 1500 && light > 20000 && wrong == 0, "{wrong}");
}

/// Texture, transparency, lines, particles and the settings with 4 samples.
#[test]
fn textures_lines_and_blending() {
    let Some(gpu) = gpu() else { return };
    let mut scene = Scene::default();
    // Red, green, blue and white texels, the top row first.
    let texels = [[255, 0, 0], [0, 255, 0], [0, 0, 255], [255; 3]];
    let texels = texels.map(|[r, g, b]| [r, g, b, 255]).concat();
    let texture = scene
        .add_texture(Texture::new(2, 2, texels, true).unwrap())
        .unwrap();
    let mut maps = [None; 7];
    maps[Map::Base as usize] = Some(texture);
    let image = scene
        .add_material(Material {
            maps,
            ..Material::unlit(Color::WHITE)
        })
        .unwrap();
    let quad = Geometry {
        positions: vec![[-1., -1., 0.], [1., -1., 0.], [1., 1., 0.], [-1., 1., 0.]],
        normals: vec![[0., 0., 1.]; 4],
        uv: vec![[0., 1.], [1., 1.], [1., 0.], [0., 0.]],
        indices: vec![0, 1, 2, 0, 2, 3],
    };
    let quad = scene.add_geometry(&quad, &[]).unwrap();
    scene.add_object(Object::new(quad, image)).unwrap();
    let glass = scene
        .add_material(Material {
            opacity: 0.25,
            ..Material::unlit(Color::BLACK)
        })
        .unwrap();
    let half = Object::new(quad, glass).at(at(0.5, 0., 1.), v(0.5, 1., 1.));
    let half = scene.add_object(half).unwrap();
    let wide = scene
        .add_material(Material {
            line_width: 4.,
            ..Material::unlit(Color::new(1., 1., 0.))
        })
        .unwrap();
    let line = vec![[v(-1., 0., -1.), v(1., 0., -1.)]];
    let line = scene.add_lines(&line, &[]).unwrap();
    let line = scene
        .add_object(Object {
            overlay: true,
            visible: false,
            ..Object::new(line, wide)
        })
        .unwrap();
    let camera = Camera {
        eye: v(0., 0., 10.),
        target: Vec3::ZERO,
        up: Vec3::Y,
        lens: Lens::Orthographic { height: 2. },
        ..Camera::default()
    };
    let mut view = view(camera, [66, 66]);
    view.background = Color::BLACK;
    for samples in [1, 4] {
        let settings = Settings {
            srgb: true,
            samples,
        };
        let mut renderer = Renderer::new(&gpu, scene.clone(), settings).unwrap();
        let pixel = |f: &Frame, x: usize, y: usize| {
            let k = 4 * (66 * y + x);
            [f.rgba[k], f.rgba[k + 1], f.rgba[k + 2]]
        };
        renderer.scene_mut().set_visible(half, false);
        let frame = renderer.render(&view).unwrap();
        // The centers of the four texels.
        // A texture filter has weights with 8 bits, so compare the light within 1/256 and the
        // rounding of the image.
        let light = |c: u8| srgb_to_linear(f32::from(c) / 255.);
        for (x, y, expected) in [
            (16, 16, [255, 0, 0]),
            (49, 16, [0, 255, 0]),
            (16, 49, [0, 0, 255]),
            (49, 49, [255; 3]),
        ] {
            for (a, b) in pixel(&frame, x, y).into_iter().zip(expected) {
                assert!(
                    (light(a) - light(b)).abs() < 1. / 256. + 0.5 / 255.,
                    "{x} {y}: {a} {b}"
                );
            }
        }
        renderer.scene_mut().set_visible(half, true);
        let glass = renderer.render(&view).unwrap();
        assert_eq!(pixel(&glass, 16, 49), pixel(&frame, 16, 49));
        // Three quarters of the light, in sRGB.
        let expected = [225, 225, 225];
        let actual = pixel(&glass, 49, 49);
        println!("{samples} samples: {actual:?} for {expected:?} behind the glass");
        assert!(actual.iter().zip(expected).all(|(a, b)| a.abs_diff(b) <= 2));
        // An overlay line is visible through the surface and has its width in pixels.
        renderer.scene_mut().set_visible(line, true);
        let frame = renderer.render(&view).unwrap();
        let rows: Vec<usize> = (0..66)
            .filter(|&y| pixel(&frame, 20, y) == [255, 255, 0])
            .collect();
        assert_eq!(rows, [31, 32, 33, 34]);
    }
    let bad = Settings {
        srgb: true,
        samples: 3,
    };
    assert!(matches!(
        Renderer::new(&gpu, Scene::default(), bad),
        Err(Error::InvalidInput(_))
    ));
}

/// Draw the example scenes. Any adapter gives the same image, except at outlines. Set
/// `CHRONO_FRAMES` to a directory to keep the pixels for rust/tests/render-gpu.cjs.
#[test]
fn gallery_images() {
    let Some(gpu) = common::gpu() else { return };
    let folder = std::env::var_os("CHRONO_FRAMES").map(std::path::PathBuf::from);
    for name in gallery::NAMES {
        let mut images = vec![];
        for samples in [1, 4] {
            let (scene, view) = gallery::build(name, [320, 240]).unwrap();
            let settings = Settings {
                samples,
                ..Settings::default()
            };
            let mut renderer = Renderer::new(&gpu, scene, settings).unwrap();
            let frame = renderer.render(&view).unwrap();
            assert_eq!(frame.rgba, renderer.render(&view).unwrap().rgba);
            if let Some(folder) = &folder {
                let path = folder.join(format!("{name}-{samples}.rgba"));
                std::fs::write(path, &frame.rgba).unwrap();
            }
            images.push(frame.rgba);
        }
        // Four samples only change the pixels at an outline or a line.
        let changed = images[0]
            .as_chunks::<4>()
            .0
            .iter()
            .zip(images[1].as_chunks::<4>().0)
            .filter(|(a, b)| a.iter().zip(*b).any(|(a, b)| a.abs_diff(*b) > 2))
            .count();
        println!("{name}: {changed} of 76800 pixels change with 4 samples");
        assert!((1..15_000).contains(&changed));
    }
}
