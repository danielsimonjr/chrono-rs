//! Cameras, symbols and element meshes against Chrono, from src/tests/rust/vsg-display.sh.
use chrono_rs::{
    color::{Color, Colormap},
    math::{Frame, Quat, Vec3},
    render::{
        camera::{drag_point, Chase, Key, Mode, Orbit},
        fea::{self, DataType, Element, Node, Settings},
        symbols::{
            self, between, BodyState, Contact, ContactDraw, ContactLabel, LinkState, Options,
        },
        Camera, Material, Object, Scene, Shape, Sun, View,
    },
};

fn rows() -> Vec<Vec<f64>> {
    let row = |line: &str| line.split(',').map(|v| v.parse().unwrap()).collect();
    include_str!("vsg-display.csv").lines().map(row).collect()
}

fn xyz(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn frame(v: &[f64]) -> Frame {
    Frame::new(xyz(v), Quat::new(v[3], v[4], v[5], v[6]))
}

#[test]
fn chase_camera_matches_chrono() {
    let driver = Frame::new(
        Vec3::new(0.4, 0.3, 0.9),
        Quat::from_axis_angle(Vec3::Z, 0.1),
    );
    let target = Vec3::new(0.2, 0., 0.5);
    let start = Chase::new(Frame::IDENTITY, target, driver, [6., 1.5], Vec3::Z);
    let mut camera = start.clone().unwrap();
    let (mut count, mut largest) = (0, 0f64);
    for r in rows().iter().filter(|r| r[0] == 0.) {
        camera.body = frame(&r[3..]);
        let arg = r[2] as i32;
        match r[1] as i32 {
            1 => camera.zoom(arg),
            2 => camera.turn(arg),
            3 => camera.raise(arg),
            4 => camera.set_mode(Mode::ALL[arg as usize]),
            5 => camera.set_angle(r[2]),
            _ => {}
        }
        camera.update(0.02);
        largest = largest.max((camera.position() - xyz(&r[10..])).norm());
        largest = largest.max((camera.target() - xyz(&r[13..])).norm());
        count += 1;
    }
    println!("chase: {count} steps, {largest:e} m");
    assert!(count == 110 && largest < 1e-12);
    // The body left the view of the tracking camera.
    assert_eq!(camera.mode(), Mode::Chase);
    assert!(Chase::new(Frame::IDENTITY, target, driver, [f64::NAN, 1.], Vec3::Z).is_none());
    // SetMultLimits: with the upper limit 1.015 the zoom factor grows by 1.01 twice and then
    // stops, so five steps end where two steps of the default limits end.
    let mut limited = start.clone().unwrap();
    let mut free = start.clone().unwrap();
    assert_eq!(limited.limits, [0.5, 10.]);
    limited.limits = [0.5, 1.015];
    for _ in 0..5 {
        limited.zoom(1);
    }
    for _ in 0..2 {
        free.zoom(1);
    }
    let mut third = free.clone();
    third.zoom(1);
    for camera in [&mut limited, &mut free, &mut third] {
        for _ in 0..400 {
            camera.update(0.02);
        }
    }
    assert_eq!(limited.position(), free.position());
    assert!((third.position() - free.position()).norm() > 1e-3);
    // Reaching the lower limit switches to the inside view: 1 / 1.01^2 is below 0.985.
    let (mut low, mut once) = (start.clone().unwrap(), start.unwrap());
    low.limits = [0.985, 10.];
    low.zoom(-1);
    assert_eq!(low.mode(), Mode::Chase);
    low.zoom(-1);
    assert_eq!(low.mode(), Mode::Inside);
    once.zoom(-1);
    once.zoom(-1);
    assert_eq!(once.mode(), Mode::Chase);
    assert!(Chase::new(Frame::IDENTITY, target, driver, [1., 1.], 2. * Vec3::Z).is_none());
}

fn orbit(y_up: bool) -> Orbit {
    let position = if y_up { [3., 2., -4.] } else { [3., -4., 2.] };
    let mut camera = Orbit::new(xyz(&position), Vec3::new(0.5, 0.2, 0.3), y_up).unwrap();
    camera.speeds[2] = 0.05;
    camera
}

#[test]
fn mouse_camera_matches_chrono_irrlicht() {
    let mut camera = orbit(false);
    let (mut count, mut largest) = (0, 0f64);
    for r in rows().iter().filter(|r| r[0] == 1.) {
        match r[1] as i32 {
            0 => camera.pointer([r[2], r[3]]),
            1 => camera.button(r[2] as usize, r[3] != 0.),
            2 => camera.wheel(r[2]),
            3 => camera.key(Key::ALL[r[2] as usize], r[3] != 0.),
            _ => camera = orbit(r[2] != 0.),
        }
        camera.animate();
        let c = camera.camera();
        for (a, b) in [(c.eye, &r[4..]), (c.target, &r[7..]), (c.up, &r[10..])] {
            largest = largest.max((a - xyz(b)).norm());
        }
        count += 1;
    }
    // Irrlicht computes with f32 at coordinates up to 8 m, for up to 40 images.
    println!("mouse: {count} images, {largest:e} m");
    assert!(count == 88 && largest < 2e-5);
}

/// The rules that differ from the C++.
#[test]
fn mouse_camera_keeps_its_limits() {
    let distance = |c: &Orbit| (c.camera().eye - c.camera().target).norm();
    let mut camera = orbit(true);
    for _ in 0..500 {
        camera.wheel(1.);
    }
    camera.animate();
    assert!((distance(&camera) - 0.6).abs() < 1e-12);
    // The end of a zoom drag does not move the camera.
    let mut camera = orbit(true);
    camera.button(0, true);
    camera.button(1, true);
    camera.animate();
    camera.pointer([-0.05, 0.]);
    camera.animate();
    let dragged = distance(&camera);
    assert!((dragged - distance(&orbit(true)) - 5.).abs() < 1e-9);
    camera.button(0, false);
    camera.button(1, false);
    camera.animate();
    assert!((distance(&camera) - dragged).abs() < 1e-9);
    // A second drag starts without a jump.
    let mut camera = orbit(true);
    camera.button(1, true);
    camera.animate();
    camera.button(1, false);
    camera.animate();
    camera.pointer([0.9, 0.1]);
    camera.button(1, true);
    camera.animate();
    camera.animate();
    assert!((camera.camera().target - Vec3::new(0.5, 0.2, 0.3)).norm() < 1e-12);
    // A turn keeps the distance.
    let start = distance(&camera);
    camera.auto_rotate(30.);
    assert!((distance(&camera) - start).abs() < 1e-12);
    assert!(Orbit::new(Vec3::X, Vec3::X, true).is_none());
    assert!(!camera.set(Vec3::X, Vec3::X));
}

#[test]
fn point_frames_match_chrono_vsg() {
    let mut largest = 0f64;
    for r in rows().iter().filter(|r| r[0] == 2.) {
        let (f, length) = between(xyz(&r[1..]), xyz(&r[4..]));
        let expected = frame(&r[7..]);
        largest = largest
            .max((f.position - expected.position).norm())
            .max((length - r[14]).abs());
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            let d = f.rotation.rotate(axis) - expected.rotation.rotate(axis);
            largest = largest.max(d.norm());
        }
    }
    println!("point frames: {largest:e}");
    assert!(largest < 1e-14);
}

#[derive(Default)]
struct Case {
    settings: Settings,
    items: Vec<Item>,
    vertices: Vec<Vec<f64>>,
    triangles: Vec<Vec<f64>>,
    normals: Vec<Vec3>,
}

enum Item {
    Solid(Vec<usize>, [f64; 4]),
    Beam(Vec<fea::SectionLine>, Vec<Frame>, Vec<f64>),
    Shell(bool, usize, Vec<Vec3>, Vec<f64>),
}

#[test]
fn element_meshes_match_chrono() {
    let mut nodes = vec![];
    let mut cases: Vec<Case> = vec![];
    for r in rows() {
        let v = &r[1..];
        let indices = || v.iter().map(|&i| i as usize).collect::<Vec<_>>();
        match r[0] as i32 {
            10 => cases.push(Case {
                settings: Settings {
                    data: DataType::ALL[v[0] as usize],
                    smooth: v[1] != 0.,
                    shrink: Some(v[2]).filter(|&f| f > 0.),
                    undeformed: v[3] != 0.,
                    range: [v[4], v[5]],
                    colormap: Colormap::ALL[v[6] as usize],
                    color: Color::new(v[7] as f32, v[8] as f32, v[9] as f32),
                },
                ..Case::default()
            }),
            11 => nodes.push(Node {
                position: xyz(v),
                reference: xyz(&v[3..]),
                speed: xyz(&v[6..]),
                acceleration: xyz(&v[9..]),
                field: v[12],
            }),
            code @ 12..=22 => {
                let case = cases.last_mut().unwrap();
                match (code, case.items.last_mut()) {
                    (12, _) => case.items.push(Item::Solid(
                        indices()[..4].to_vec(),
                        [v[4], v[5], v[6], v[7]],
                    )),
                    (13, _) => case.items.push(Item::Solid(indices(), [0.; 4])),
                    (14, _) => {
                        let section = if v[0] == 0. {
                            fea::circular_section(v[1], v[2] as usize)
                        } else {
                            fea::rectangular_section(v[1], v[2])
                        };
                        case.items.push(Item::Beam(section, vec![], vec![]));
                    }
                    (15, Some(Item::Beam(_, frames, values))) => {
                        frames.push(frame(v));
                        values.push(v[7]);
                    }
                    (16, _) => {
                        let shell = Item::Shell(v[0] != 0., v[1] as usize, vec![], vec![]);
                        case.items.push(shell);
                    }
                    (17, Some(Item::Shell(_, _, points, values))) => {
                        points.push(xyz(v));
                        values.push(v[3]);
                    }
                    (20, _) => case.vertices.push(v.to_vec()),
                    (21, _) => case.triangles.push(v.to_vec()),
                    (22, _) => case.normals.push(xyz(v)),
                    _ => panic!("unexpected row {r:?}"),
                }
            }
            _ => {}
        }
    }
    assert_eq!((nodes.len(), cases.len()), (16, 23));
    let mut largest = [0f64; 3];
    for case in &cases {
        let elements: Vec<_> = case.items.iter().map(element).collect();
        let s = fea::surface(&nodes, &elements, &case.settings).unwrap();
        assert_eq!(s.positions.len(), case.vertices.len());
        assert_eq!(s.triangles.len(), case.triangles.len());
        assert_eq!(s.normals.len(), case.normals.len());
        for ((p, c), v) in s.positions.iter().zip(&s.colors).zip(&case.vertices) {
            largest[0] = largest[0].max((*p - xyz(v)).norm());
            for (a, b) in [c.r, c.g, c.b].into_iter().zip(&v[3..]) {
                largest[1] = largest[1].max((f64::from(a) - b).abs());
            }
        }
        for (k, t) in case.triangles.iter().enumerate() {
            assert_eq!(s.triangles[k].map(f64::from), t[..3]);
            if case.settings.smooth {
                assert_eq!(s.normal_triangles[k].map(f64::from), t[3..]);
            }
        }
        for (a, b) in s.normals.iter().zip(&case.normals) {
            largest[2] = largest[2].max((*a - *b).norm());
        }
        // The scene mesh has three vertices for each triangle.
        let (g, colors) = s.geometry();
        assert!(g.valid() && colors.len() == 3 * s.triangles.len());
    }
    println!(
        "elements: position {:e} m, color {:e}, normal {:e}",
        largest[0], largest[1], largest[2]
    );
    assert!(largest[0] < 1e-14 && largest[1] < 1e-7 && largest[2] < 1e-13);
}

fn element(item: &Item) -> Element<'_> {
    match item {
        Item::Solid(ids, values) => match ids.as_slice() {
            &[a, b, c, d] => Element::Tetrahedron([a, b, c, d], Some(*values)),
            _ => Element::Hexahedron(ids.as_slice().try_into().unwrap()),
        },
        Item::Beam(section, frames, values) => Element::Beam {
            frames,
            values,
            section,
        },
        Item::Shell(triangle, resolution, points, values) => Element::Shell {
            triangle: *triangle,
            resolution: *resolution,
            points,
            values,
        },
    }
}

/// Meshes that the C++ does not shade or that it writes outside of its arrays.
#[test]
fn mixed_meshes_and_faces_have_normals() {
    let triangle = [Vec3::ZERO, Vec3::X, 0.5 * Vec3::X + Vec3::Y];
    let ids = [0, 1, 2, 3];
    let node = |p: Vec3| Node {
        position: p,
        reference: p,
        ..Node::default()
    };
    let nodes = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z].map(node);
    let settings = Settings {
        smooth: true,
        ..Settings::default()
    };
    let shell = Element::Shell {
        triangle: true,
        resolution: 2,
        points: &triangle,
        values: &[],
    };
    let mixed = [Element::Tetrahedron(ids, None), shell];
    let s = fea::surface(&nodes, &mixed, &settings).unwrap();
    assert!(s.normals.len() == 7 && s.normals.iter().all(|n| (n.norm() - 1.).abs() < 1e-14));
    let faces = Settings {
        data: DataType::LoadSurfaces,
        ..settings
    };
    let s = fea::surface(&nodes, &[Element::Face(triangle), mixed[0].clone()], &faces).unwrap();
    assert_eq!(
        (s.normals, s.normal_triangles),
        (vec![Vec3::Z], vec![[0; 3]])
    );
    let none = Settings {
        data: DataType::None,
        ..settings
    };
    assert_eq!(
        fea::surface(&nodes, &mixed, &none),
        Some(fea::Surface::default())
    );
    // Invalid input.
    let empty = Settings {
        range: [1., 1.],
        ..settings
    };
    assert!(fea::surface(&nodes, &mixed, &empty).is_none());
    assert!(fea::surface(&nodes[..3], &mixed, &settings).is_none());
    assert!(fea::polyline_section(&[vec![Vec3::Y]]).is_none());
    // A zero chord divides by zero in C++: no normal along X.
    assert!(fea::polyline_section(&[vec![Vec3::Y, Vec3::Y]]).is_none());
    assert!(fea::polyline_section(&[vec![Vec3::Y, Vec3::Z, Vec3::Y]]).is_none());
    let line = fea::polyline_section(&[vec![Vec3::Y, Vec3::Z, -Vec3::Y]]).unwrap();
    assert_eq!(line[0].normals[1], Vec3::new(0., 0., -1.));
}

#[test]
fn symbols_show_a_system() {
    let mut scene = Scene::default();
    let symbols = symbols::Symbols::new(&mut scene).unwrap();
    let view = |scene: &Scene| {
        let camera = Camera::default();
        let packed = scene
            .pack(&View::new(camera, [64, 64], Sun::default()))
            .unwrap();
        packed.instances.len() / 16
    };
    assert_eq!(view(&scene), 0);
    let at = |x: f64| Frame::new(x * Vec3::X, Quat::IDENTITY);
    let turned = Frame::new(Vec3::Y, Quat::from_axis_angle(Vec3::Z, 0.5));
    let body = |fixed| BodyState {
        frame: at(1.),
        com: at(1.1),
        fixed,
    };
    let link = LinkState {
        frames: [at(0.), turned],
        force: Vec3::new(3., 0., 4.),
        torque: Vec3::new(0., -2., 0.),
    };
    let contact = Contact {
        points: [Vec3::ZERO, 0.1 * Vec3::Z],
        plane: turned.rotation,
        distance: -0.1,
        force: Vec3::new(10., 3., 4.),
        torque: Vec3::new(1., 0., 2.),
    };
    let options = Options {
        frames: [1., 0.5, 0.4, 0.3, 0.2],
        com: 0.1,
        contacts: Some(ContactDraw::Normal),
        link_scale: 0.5,
        ..Options::default()
    };
    let bodies = [body(false), body(true)];
    assert!(symbols.update(&mut scene, &options, &bodies, &[link], &[contact; 2]));
    // World, body, COM, two link frames, COM symbol, link load and two contacts.
    assert_eq!(view(&scene), 9);
    // RenderCOGFrames: the COM frame is the third kind and shows through its body.
    assert!(matches!(
        symbols::FrameKind::ALL[2],
        symbols::FrameKind::Com
    ));
    assert!(symbols::FrameKind::Com.overlay());
    // With only those frames shown, one symbol stands at the center of mass of the free body.
    let mut only = Options::default();
    only.frames[symbols::FrameKind::Com as usize] = 0.4;
    assert!(symbols.update(&mut scene, &only, &bodies, &[link], &[contact; 2]));
    let camera = View::new(Camera::default(), [64, 64], Sun::default());
    let instances = scene.pack(&camera).unwrap().instances;
    assert_eq!(instances.len(), 16);
    assert!(instances.contains(&1.1));

    let normal = turned.rotation.rotate(Vec3::X);
    let vector = |mode: ContactDraw| mode.vector(&contact, 2.);
    let (a, b, _) = vector(ContactDraw::Normal);
    assert!(a == contact.points[1] && (b - (a - 2. * normal)).norm() < 1e-15);
    assert_eq!(
        vector(ContactDraw::Distance).2,
        Color::new(1., 60. / 255., 60. / 255.)
    );
    assert!((vector(ContactDraw::NormalForce).1 - 20. * normal).norm() < 1e-14);
    let force = vector(ContactDraw::Force).1;
    assert!((force - turned.rotation.rotate(2. * contact.force)).norm() < 1e-14);
    let values = ContactLabel::ALL.map(|m| m.value(&contact));
    let norms = [125f64.sqrt(), 5f64.sqrt()];
    assert_eq!(values, [-0.1, norms[0], 10., 5., norms[1], 1., 2.]);
    let loads: Vec<_> = (0..9).map(|m| symbols::link_value(&link, m)).collect();
    let expected = [5., 3., 0., 4., 2., 0., -2., 0.].map(Some);
    assert!(loads[..8] == expected && loads[8].is_none());
}

#[test]
fn labels_match_printf() {
    let texts = [0., 5., -0.12345, 123456., 1e-7, -2.5e10].map(symbols::label);
    let expected = [
        "     0",
        "     5",
        "-0.123",
        " 1.23e+05",
        " 1e-07",
        "-2.5e+10",
    ];
    assert_eq!(texts, expected);
    let legend = |range, bimodal| symbols::legend(range, bimodal).unwrap();
    assert_eq!(
        legend([0., 1.], false),
        ["0.00", "0.25", "0.50", "0.75", "1.00"]
    );
    let expected = ["-4.00", "-2.00", "0.00", "5.0e+02", "1.0e+03"];
    assert_eq!(legend([-4., 1000.], true), expected);
    assert!(symbols::legend([1., 1.], false).is_none());
    assert!(symbols::legend([1., 2.], true).is_none());
    assert_eq!(symbols::image_name(42), "img_00042.png");
}

#[test]
fn drag_and_png() {
    let mut scene = Scene::default();
    let gray = scene.add_material(Material::default()).unwrap();
    let ball = scene.shape(Shape::Sphere(1.), gray).unwrap();
    let ball = scene.add_object(ball).unwrap();
    let camera = Camera {
        eye: Vec3::new(-8., 1., 3.),
        ..Camera::default()
    };
    let size = [200, 100];
    let (start, direction) = camera.ray([100., 50.], size).unwrap();
    let (object, _, distance) = scene.pick(start, direction).unwrap();
    assert_eq!(object, ball);
    let grabbed = start + distance * direction;
    // The same pixel gives the same point. Another pixel gives a point at the same depth.
    let same = drag_point(&camera, [100., 50.], size, grabbed).unwrap();
    assert!((same - grabbed).norm() < 1e-12);
    let moved = drag_point(&camera, [140., 20.], size, grabbed).unwrap();
    let forward = (camera.target - camera.eye).normalized();
    assert!((moved - grabbed).dot(forward).abs() < 1e-12);
    let pixel = camera.project(moved, size).unwrap().0;
    assert!((pixel[0] - 140.).abs() < 1e-9 && (pixel[1] - 20.).abs() < 1e-9);
    assert!(drag_point(&camera, [0., 0.], size, camera.eye - forward).is_none());

    // The display writes its PNG files with the one PNG writer of the port, sensor::save::png (stb level 8).
    let file = chrono_rs::sensor::save::png(&[255, 0, 0, 255], 1, 1, 4, false).unwrap();
    let text: String = file.iter().map(|b| format!("{b:02x}")).collect();
    assert!(text.starts_with("89504e470d0a1a0a"));
    assert!(text.contains("49484452000000010000000108060000001f15c489"));
    assert!(text.ends_with("0000000049454e44ae426082"));
    // The IDAT chunk inflates to the filtered row: filter 0, then the pixel.
    let idat = text.find("49444154").unwrap() / 2;
    let length = u32::from_be_bytes(file[idat - 4..idat].try_into().unwrap()) as usize;
    let rows = chrono_rs::hdf5::inflate::inflate(&file[idat + 4..idat + 4 + length], 64).unwrap();
    assert_eq!(rows, [0, 255, 0, 0, 255]);
    let save = chrono_rs::sensor::save::png;
    assert!(save(&[0; 4], 2, 1, 4, false).is_none() && save(&[], 0, 1, 4, false).is_none());
    // A large uniform image compresses.
    let large = save(&[7; 80_000], 200, 100, 4, false).unwrap();
    assert!(large.len() < 2_000);
}

#[test]
fn segments_of_arrows_and_boxes() {
    let arrow = symbols::arrow(Vec3::ZERO, 2. * Vec3::X, Vec3::Y, false);
    assert_eq!(arrow.len(), 3);
    assert!(
        (arrow[1][1] - Vec3::new(1.75, 0., 0.25)).norm() < 1e-14
            || (arrow[2][1] - Vec3::new(1.75, 0., 0.25)).norm() < 1e-14
    );
    let edges = symbols::box_edges(-Vec3::X, Vec3::new(1., 2., 3.));
    let total: f64 = edges.iter().map(|[a, b]| (*b - *a).norm()).sum();
    assert!(edges.len() == 12 && (total - 28.).abs() < 1e-14);
    let spiral = chrono_rs::render::camera::rotational_spring(1., [0., std::f64::consts::TAU], 50);
    assert!((spiral[50] - 0.9 * Vec3::X).norm() < 1e-14);
    let mut scene = Scene::default();
    let mesh = scene.add_lines(&edges, &[]).unwrap();
    let material = scene.add_material(Material::unlit(Color::WHITE)).unwrap();
    assert!(scene.add_object(Object::new(mesh, material)).is_some());
}
