//! Packed scenes of the renderer against double-precision geometry.
use chrono_rs::{
    color::Color,
    math::{Frame, Quat, Vec3},
    render::{
        scene::{Pipeline, INSTANCE_FLOATS, MATERIAL_FLOATS, VERTEX_FLOATS},
        shapes::Barrel,
        view::{linear_to_srgb, srgb_to_linear, VIEW_FLOATS},
        Camera, Lens, Light, Material, Object, Particle, Scene, Shape, Sun, Texture, View,
    },
};

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn at(x: f64, y: f64, z: f64) -> Frame {
    Frame {
        position: v(x, y, z),
        ..Frame::IDENTITY
    }
}

fn view(camera: Camera) -> View {
    View::new(camera, [800, 600], Sun::default())
}

/// Multiply as the vertex shader does, in single precision.
fn clip(view: &[f32], instance: &[f32], p: [f32; 3]) -> [f32; 4] {
    let w: Vec<f32> = instance[..12]
        .as_chunks::<4>()
        .0
        .iter()
        .map(|r| r[0] * p[0] + r[1] * p[1] + r[2] * p[2] + r[3])
        .collect();
    std::array::from_fn(|i| view[i] * w[0] + view[4 + i] * w[1] + view[8 + i] * w[2] + view[12 + i])
}

#[test]
fn packed_buffers_project_like_double_precision() {
    let tilt = Quat::from_axis_angle(v(1., 2., 3.).normalized(), 0.7);
    // The second place is 2000 km from the world origin.
    for center in [Vec3::ZERO, v(2e6, -1.5e6, 300.)] {
        for lens in [
            Lens::Perspective { fov_y_deg: 40. },
            Lens::Orthographic { height: 6. },
        ] {
            let camera = Camera {
                eye: center + v(-9., 4., 5.),
                target: center,
                lens,
                ..Camera::default()
            };
            let mut scene = Scene::default();
            let material = scene.add_material(Material::default()).unwrap();
            let scale = v(1.5, 0.5, 2.);
            let frame = Frame {
                position: center + v(0.25, -0.5, 1.),
                rotation: tilt,
            };
            let object = scene.shape(Shape::Ellipsoid(scale), material).unwrap();
            scene.add_object(Object { frame, ..object }).unwrap();
            let packed = scene.pack(&view(camera)).unwrap();
            assert_eq!(packed.view.len(), VIEW_FLOATS);
            let mut largest = 0f64;
            for vertex in scene.vertices().as_chunks::<VERTEX_FLOATS>().0 {
                let p = [vertex[0], vertex[1], vertex[2]];
                let [x, y, z, w] = clip(&packed.view, &packed.instances, p).map(f64::from);
                let world = frame.transform_point(v(
                    f64::from(p[0]) * scale.x,
                    f64::from(p[1]) * scale.y,
                    f64::from(p[2]) * scale.z,
                ));
                let ([px, py], depth) = camera.project(world, [800, 600]).unwrap();
                largest = largest.max(((x / w + 1.) * 400. - px).abs());
                largest = largest.max(((1. - y / w) * 300. - py).abs());
                let expected = match lens {
                    Lens::Perspective { .. } => 0.05 * (500. - depth) / (depth * 499.95),
                    Lens::Orthographic { .. } => (500. - depth) / 499.95,
                };
                assert!((z / w - expected).abs() < 1e-6, "{} {expected}", z / w);
            }
            println!("largest pixel error {largest:e}");
            assert!(largest < 1e-3, "{largest}");
        }
    }
}

#[test]
fn rays_invert_the_projection() {
    for lens in [
        Lens::Perspective { fov_y_deg: 55. },
        Lens::Orthographic { height: 3. },
    ] {
        let camera = Camera {
            eye: v(3., -4., 2.),
            target: v(0.5, 0.25, 1.),
            lens,
            ..Camera::default()
        };
        for pixel in [[0., 0.], [799.5, 0.25], [400., 300.], [12., 580.]] {
            let (start, direction) = camera.ray(pixel, [800, 600]).unwrap();
            assert!((direction.norm() - 1.).abs() < 1e-14);
            let ([x, y], _) = camera.project(start + direction * 7., [800, 600]).unwrap();
            assert!((x - pixel[0]).abs() < 1e-9 && (y - pixel[1]).abs() < 1e-9);
        }
    }
    let bad = Camera {
        target: v(-10., 0., 0.),
        ..Camera::default()
    };
    assert!(bad.axes().is_none() && bad.ray([0., 0.], [8, 8]).is_none());
    let parallel = Camera {
        up: Vec3::X,
        ..Camera::default()
    };
    assert!(parallel.rows(1.).is_none());
}

#[test]
fn equal_objects_share_one_draw() {
    let mut scene = Scene::default();
    let gray = scene.add_material(Material::default()).unwrap();
    let glass = scene
        .add_material(Material {
            opacity: 0.5,
            ..Material::default()
        })
        .unwrap();
    for i in 0..100 {
        let object = scene.shape(Shape::Box(v(1., 2., 3.)), gray).unwrap();
        let frame = at(0., i as f64, 0.);
        scene.add_object(Object { frame, ..object }).unwrap();
    }
    assert_eq!(scene.vertices().len(), 24 * VERTEX_FLOATS);
    // Farther transparent objects come first.
    for x in [1., 5., 3.] {
        let object = scene.shape(Shape::Sphere(0.5), glass).unwrap();
        let frame = at(x, 0., 0.);
        scene.add_object(Object { frame, ..object }).unwrap();
    }
    scene.take_changes().unwrap();
    let packed = scene.pack(&view(Camera::default())).unwrap();
    assert_eq!(packed.draws[0].pipeline, Pipeline::Solid);
    assert_eq!(
        (packed.draws[0].indices, packed.draws[0].instances),
        (36, 100)
    );
    let x: Vec<f32> = packed.draws[1..]
        .iter()
        .flat_map(|d| {
            assert_eq!(d.pipeline, Pipeline::Transparent);
            (d.first_instance..d.first_instance + d.instances)
                .map(|i| packed.instances[i as usize * INSTANCE_FLOATS + 3])
        })
        .collect();
    assert_eq!(x, [5., 3., 1.]);

    // A new pose changes one instance and no vertex.
    assert!(scene.set_pose(7, at(0.5, 0., 0.)));
    assert!(scene.take_changes().is_none());
    let moved = scene.pack(&view(Camera::default())).unwrap();
    let values = packed.instances.iter().zip(&moved.instances);
    assert_eq!(values.filter(|(a, b)| a != b).count(), 2);
    assert!(scene.set_visible(7, false));
    let hidden = scene.pack(&view(Camera::default())).unwrap();
    assert_eq!(hidden.draws[0].instances, 99);
}

#[test]
fn particles_draw_as_instances() {
    let mut scene = Scene::default();
    let material = scene.add_material(Material::default()).unwrap();
    let object = scene.shape(Shape::Sphere(0.1), material).unwrap();
    let id = scene.add_object(object).unwrap();
    let particles = (0..5)
        .map(|i| Particle {
            frame: at(i as f64, 0., 0.),
            color: Color::new(1., 0.5, 0.),
            scale: Vec3::new(1., 1., 1.),
            visible: i != 2,
        })
        .collect();
    assert!(scene.set_particles(id, particles));
    let packed = scene.pack(&view(Camera::default())).unwrap();
    assert_eq!(packed.draws.len(), 1);
    assert_eq!(packed.draws[0].instances, 4);
    assert_eq!(packed.instances[INSTANCE_FLOATS + 3], 1.);
    assert!((packed.instances[13] - srgb_to_linear(0.5)).abs() < 1e-7);
    // The index of a picked particle counts the hidden ones.
    let down = v(0., 0., -1.);
    let (object, particle, distance) = scene.pick(v(4., 0., 5.), down).unwrap();
    assert_eq!((object, particle), (id, 4));
    // The mesh has a vertex at the pole.
    assert!((distance - 4.9).abs() < 1e-7);
    assert!(scene.pick(v(2., 0., 5.), down).is_none());
}

#[test]
fn picking_finds_the_nearest_surface() {
    let mut scene = Scene::default();
    let m = scene.add_material(Material::default()).unwrap();
    let near = scene.shape(Shape::Box(v(1., 1., 4.)), m).unwrap();
    let far = scene.shape(Shape::Box(v(2., 2., 2.)), m).unwrap();
    let frame = Frame {
        position: v(3., 0., 0.),
        rotation: Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_4),
    };
    let near = scene.add_object(Object { frame, ..near }).unwrap();
    let frame = at(8., 0., 0.);
    let far = scene.add_object(Object { frame, ..far }).unwrap();
    // The ray runs just beside the edge of the turned box.
    let hit = scene.pick(v(0., 1e-3, 0.5), Vec3::X).unwrap();
    assert_eq!(hit.0, near);
    assert!((hit.2 - (3. - 0.5f64.sqrt() + 1e-3)).abs() < 1e-12);
    let hit = scene.pick(v(0., 0.9, 0.5), Vec3::X).unwrap();
    assert_eq!(hit.0, far);
    assert!((hit.2 - 7.).abs() < 1e-12);
    assert!(scene.pick(v(0., 0.9, 0.5), -Vec3::X).is_none());
    let bounds = scene.bounds();
    assert!((bounds.max.x - 9.).abs() < 1e-12 && (bounds.max.z - 2.).abs() < 1e-12);
}

#[test]
fn cascades_cover_the_view_and_move_by_texels() {
    let mut scene = Scene::default();
    let m = scene.add_material(Material::default()).unwrap();
    let ground = scene.shape(Shape::Box(v(60., 60., 1.)), m).unwrap();
    scene.add_object(ground).unwrap();
    let sun = Sun {
        shadows: true,
        ..Sun::default()
    };
    let camera = |x: f64| Camera {
        eye: v(x, -8., 5.),
        target: v(x, 0., 0.),
        ..Camera::default()
    };
    let packed = |x: f64| scene.pack(&View::new(camera(x), [800, 600], sun)).unwrap();
    let a = packed(0.);
    assert_eq!((a.shadow_views.len(), a.shadow_draws.len()), (4, 1));
    assert_eq!(a.view[48..52], [1., 2., 0., 0.]);
    // The ambient light, then color, direction and shadow settings of the sun.
    let settings = 48 + 4 + 4 + 8;
    assert_eq!(a.view[settings], 4.);
    let inside = |p: Vec3| {
        (0..4).any(|i| {
            let m = &a.view[settings + 4 + 32 * i..];
            let q: [f32; 3] = std::array::from_fn(|r| {
                m[r] * p.x as f32 + m[4 + r] * p.y as f32 + m[8 + r] * p.z as f32 + m[12 + r]
            });
            q.iter().all(|c| (0.0..=1.0).contains(c))
        })
    };
    // Each ground point in the image has a cascade.
    let mut points = 0;
    for x in (0..800).step_by(50) {
        for y in (0..600).step_by(50) {
            let (start, d) = camera(0.).ray([x as f64, y as f64], [800, 600]).unwrap();
            let t = (0.5 - start.z) / d.z;
            let p = start + d * t;
            if t > 0. && p.x.abs() < 30. && p.y.abs() < 30. {
                points += 1;
                assert!(inside(p), "{p:?}");
            }
        }
    }
    assert!(points > 100, "{points}");
    // A small camera motion shifts each map by a whole number of texels.
    let b = packed(0.137);
    for (a, b) in a.shadow_views.iter().zip(&b.shadow_views) {
        assert_eq!(a[..12], b[..12]);
        for k in [12, 13] {
            let texels = f64::from(b[k] - a[k]) * 0.5 * 2048.;
            assert!((texels - texels.round()).abs() < 1e-3, "{texels}");
        }
    }
}

#[test]
fn sun_and_lights_follow_the_visual_system() {
    // ChVisualSystemVSG: azimuth 135 degrees and elevation 45 degrees by default.
    let d = Sun::default().direction();
    assert!((d - v(0.5, -0.5, -(0.5f64.sqrt()))).norm() < 1e-15);
    let y_up = Sun {
        y_up: true,
        ..Sun::default()
    };
    assert!((y_up.direction() - v(0.5, -(0.5f64.sqrt()), 0.5)).norm() < 1e-15);
    let lights = Sun::default().lights(&Camera::default());
    assert_eq!(lights.len(), 2);
    let shadows = Sun {
        shadows: true,
        ..Sun::default()
    };
    let lights = shadows.lights(&Camera::default());
    let directional = |light: &Light| match *light {
        Light::Directional {
            intensity, shadows, ..
        } => (intensity, shadows),
        _ => panic!("{light:?}"),
    };
    assert_eq!(directional(&lights[1]), (0.8, true));
    assert_eq!(directional(&lights[2]), (0.2, false));
    for i in 0..=255 {
        let c = i as f32 / 255.;
        assert!((linear_to_srgb(srgb_to_linear(c)) - c).abs() < 1e-5);
    }
}

#[test]
fn textures_average_light() {
    let check = [0, 255, 255, 0].map(|v| [v, v, v, 255]).concat();
    let texture = Texture::new(2, 2, check.clone(), true).unwrap();
    assert_eq!(texture.levels.len(), 2);
    assert_eq!(texture.levels[1].rgba, [188, 188, 188, 255]);
    let texture = Texture::new(2, 2, check, false).unwrap();
    assert_eq!(texture.levels[1].rgba, [128, 128, 128, 255]);
    let odd = Texture::new(5, 3, [10, 20, 30, 40].repeat(15), true).unwrap();
    let sizes: Vec<_> = odd.levels.iter().map(|l| (l.width, l.height)).collect();
    assert_eq!(sizes, [(5, 3), (2, 1), (1, 1)]);
    assert_eq!(odd.levels[2].rgba, [10, 20, 30, 40]);
    assert!(Texture::new(2, 2, vec![0; 15], true).is_none());
    assert!(Texture::new(0, 2, vec![], true).is_none());
}

#[test]
fn invalid_input_is_rejected() {
    let mut scene = Scene::default();
    assert!(scene.add_object(Object::new(0, 0)).is_none());
    let m = scene.add_material(Material::default()).unwrap();
    assert_eq!(scene.pack_materials().len(), MATERIAL_FLOATS);
    for bad in [
        Material {
            opacity: 1.5,
            ..Material::default()
        },
        Material {
            maps: [Some(0); 7],
            ..Material::default()
        },
        Material {
            roughness: f32::NAN,
            ..Material::default()
        },
    ] {
        assert!(scene.add_material(bad).is_none());
        assert!(!scene.set_material(m, bad));
    }
    assert!(scene.shape(Shape::Sphere(-1.), m).is_none());
    assert!(scene.shape(Shape::Box(v(1., f64::NAN, 1.)), m).is_none());
    let empty = Barrel {
        low: 2.,
        high: 3.,
        vertical: 1.,
        horizontal: 1.,
        offset: 0.,
    };
    assert!(scene.shape(Shape::Barrel(empty), m).is_none());
    let sphere = scene.shape(Shape::Sphere(1.), m).unwrap();
    let id = scene.add_object(sphere).unwrap();
    assert!(!scene.set_pose(id, at(f64::INFINITY, 0., 0.)));
    assert!(!scene.set_pose(id + 1, Frame::IDENTITY));
    assert!(!scene.update_geometry(sphere.mesh, &[[0.; 3]], &[[0.; 3]], &[]));
    let mut bad = view(Camera::default());
    bad.size = [0, 600];
    assert!(scene.pack(&bad).is_none());
    bad.size = [800, 600];
    bad.camera.near = 0.;
    assert!(scene.pack(&bad).is_none());
}

#[test]
fn wireframe_has_each_edge_once() {
    let mut scene = Scene::default();
    let m = scene.add_material(Material::default()).unwrap();
    let object = scene.shape(Shape::Box(v(1., 1., 1.)), m).unwrap();
    let wire = scene.add_wireframe(object.mesh).unwrap();
    // 12 edges and one diagonal for each face, 4 vertices for each line.
    assert_eq!(scene.mesh_vertices(wire), Some(4 * 18));
    assert!(scene.add_wireframe(wire).is_none());
}
