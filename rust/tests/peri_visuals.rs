//! The ChGlyphs classes of Chrono::Peridynamics, the ChNodePeri flags and
//! the force density of each bond, from src/tests/rust/peri-visuals.sh.
use chrono_rs::{
    color::Color,
    glyphs::Glyphs,
    math::Vec3,
    peridynamics::{
        BondVisual, Error, Field, Implicit, LinearElastic, Liquid, Material, Matter, Node,
        NodeVisual, Part, Range, Springs, System, Values,
    },
};

const CSV: &str = include_str!("peri-visuals.csv");
const DT: f64 = 1. / 256.;
/// Absolute tolerance of positions (m), velocities (m/s) and colors.
const TOL: f64 = 2e-13;
/// Relative tolerance of accelerations, forces and densities, which carry
/// the scale 1e7 of a force over two volumes of 1e-3 m³.
const RELATIVE: f64 = 1e-13;

fn close(x: f64, y: f64, scale: f64, what: &str) {
    assert!((x - y).abs() <= RELATIVE * scale, "{what}: {x} for {y}");
}

/// The nodes of a scene with the rate of their velocities: a grid without
/// boundary nodes for the liquid, separate pairs for the springs.
fn cloud(rate: f64, scene: usize) -> Vec<Node> {
    (0..18)
        .map(|i| {
            let position = if scene == 4 {
                Vec3::new(0.1 * (i % 2) as f64, 0.5 * (i / 2) as f64, 0.)
            } else {
                Vec3::new(
                    0.1 * (i % 3) as f64,
                    0.1 * (i / 3 % 3) as f64,
                    0.1 * (i / 9) as f64,
                )
            };
            let fixed = i == 0 || i == 5;
            Node {
                position,
                velocity: if fixed {
                    Vec3::ZERO
                } else {
                    Vec3::new(3. * position.x, -position.y, 2. * position.z) * rate
                },
                volume: 1e-3,
                fixed,
                boundary: scene != 3 && (i == 2 || i == 15),
            }
        })
        .collect()
}

const BRITTLE: Material = Material {
    young: 2e4,
    density: 1000.,
    damping: 0.002,
    max_stretch: 0.05,
};

fn matter(scene: usize) -> Matter {
    match scene {
        0 => Matter::Brittle(BRITTLE),
        1 => Matter::Implicit {
            material: Material {
                max_stretch: 0.03,
                ..BRITTLE
            },
            break_stretch: 0.09,
        },
        2 => Matter::Linear(LinearElastic {
            young: 2e4,
            density: 1000.,
            poisson: 0.3,
        }),
        3 => Matter::Liquid(Liquid {
            density: 1000.,
            viscosity: 0.01,
            pressure_stiffness: 0.5,
            compiled_quirks: true,
        }),
        _ => Matter::Springs(Springs {
            density: 1000.,
            stiffness: 600.,
            damping: 4.,
            max_stretch: Some(0.06),
        }),
    }
}

/// A scene as a system of one law or as the only part of a composite.
fn system(scene: usize, composite: bool) -> System {
    let nodes = cloud(if matches!(scene, 2 | 3) { 1. } else { 3. }, scene);
    let g = Vec3::new(0., 0., -9.81);
    let h = 0.15;
    let law = matter(scene);
    let mut model = if composite {
        let part = Part {
            matter: law,
            nodes: (0..18).collect(),
            horizon: None,
        };
        System::new_composite(nodes, vec![1.; 18], vec![part], h, g)
    } else {
        match law {
            Matter::Brittle(m) => System::new(nodes, m, h, g),
            Matter::Implicit {
                material,
                break_stretch,
            } => {
                let options = Implicit {
                    break_stretch,
                    tolerance: 1e-15,
                    max_iterations: 20_000,
                };
                System::new_implicit(nodes, material, h, g, options)
            }
            Matter::Linear(m) => System::new_linear(nodes, m, h, g),
            Matter::Springs(m) => System::new_springs(nodes, m, h, g),
            Matter::Liquid(m) => System::new_liquid(nodes, m, h, g),
        }
    }
    .unwrap();
    if scene == 1 {
        model.set_solver(1e-15, 20_000).unwrap();
    }
    if scene == 1 || scene == 4 {
        model.set_compiled_quirks(true).unwrap();
    }
    model
}

fn visual(scene: usize) -> NodeVisual {
    let mut v = NodeVisual::new(0);
    v.compiled_quirks = true;
    let named = |name: &str, min, max| Range {
        name: name.into(),
        min,
        max,
    };
    if scene == 1 {
        v.color = Some(Color::new(0.2, 0.4, 0.6));
        v.attach(Field::Velocity, named("speed", -2., 3.)).unwrap();
        v.attach(Field::Acceleration, named("push", -4., 5.))
            .unwrap();
    } else {
        for field in [Field::Velocity, Field::Acceleration] {
            v.attach(field, field.range()).unwrap();
        }
    }
    if scene == 2 {
        v.attach(Field::Dilation, Field::Dilation.range()).unwrap();
    }
    if scene == 3 {
        v.color = Some(Color::new(0.2, 0.4, 0.6));
        v.attach(Field::Density, Field::Density.range()).unwrap();
    }
    v
}

fn xyz(row: &[f64], at: usize) -> Vec3 {
    Vec3::new(row[at], row[at + 1], row[at + 2])
}

fn color(row: &[f64], at: usize) -> Color {
    Color::new(row[at] as f32, row[at + 1] as f32, row[at + 2] as f32)
}

fn vectors(values: &Values) -> &[Vec3] {
    match values {
        Values::Vector(v) => v,
        Values::Scalar(_) => panic!("vector field"),
    }
}

fn check_bonds(model: &System, v: BondVisual, rows: &[&Vec<f64>]) {
    let drawn = v.glyphs(model).unwrap();
    let Glyphs::Vectors(arrows) = &drawn.glyphs else {
        panic!("vector glyphs")
    };
    assert_eq!(arrows.len(), rows.len());
    for ((bond, (p, d, c)), row) in drawn.bonds.iter().zip(arrows).zip(rows) {
        let bond = &model.bonds()[*bond];
        assert_eq!([bond.a as f64, bond.b as f64], row[3..5]);
        assert!((*p - xyz(row, 5)).norm() <= TOL && (*d - xyz(row, 8)).norm() <= TOL);
        assert_eq!(*c, color(row, 11));
    }
}

#[test]
fn glyphs_flags_and_force_densities_match_the_compiled_classes() {
    let table: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(table.len(), 4328);
    let names = [
        "Velocity",
        "Acceleration",
        "Dilation",
        "Density",
        "speed",
        "push",
        "",
    ];
    let mut checked = 0;
    for composite in [false, true] {
        for scene in 0..5 {
            let mut model = system(scene, composite);
            let v = visual(scene);
            // The dilation, density and force density of the state before.
            let mut scalars = vec![0.; 18];
            let mut densities = vec![0.; model.bonds().len()];
            for step in 0.. {
                let rows = |kind: usize| -> Vec<&Vec<f64>> {
                    table
                        .iter()
                        .filter(|r| r[..3] == [scene as f64, step as f64, kind as f64])
                        .collect()
                };
                let head = rows(0);
                let Some(head) = head.first() else {
                    assert!(step > 2);
                    break;
                };
                if step > 0 {
                    scalars = match scene {
                        2 => {
                            let states = model.linear_states(0).unwrap();
                            states.iter().map(|s| s.dilatation).collect()
                        }
                        3 => match &v.glyphs(&model).unwrap().properties[2].values {
                            Values::Scalar(s) => s.clone(),
                            Values::Vector(_) => panic!("scalar field"),
                        },
                        _ => scalars,
                    };
                    densities = model.force_densities(true).unwrap();
                    model.step(DT, &[]).unwrap();
                }
                let drawn = v.glyphs(&model).unwrap();
                let Glyphs::Points(points) = &drawn.glyphs else {
                    panic!("point glyphs")
                };
                if scene == 2 {
                    let states = model.linear_states(0).unwrap();
                    let shown = Values::Scalar(states.iter().map(|s| s.dilatation).collect());
                    assert_eq!(drawn.properties[2].values, shown);
                }
                let nodes = rows(1);
                assert_eq!(drawn.nodes, (0..18).collect::<Vec<_>>());
                assert_eq!(points.len() as f64, head[3]);
                for (i, row) in nodes.iter().enumerate() {
                    let what = format!("scene {scene} step {step} node {i}");
                    assert_eq!(row[3], i as f64);
                    assert!((points[i].0 - xyz(row, 4)).norm() <= TOL, "{what}");
                    assert_eq!(points[i].1, color(row, 7), "{what}");
                    let speed = vectors(&drawn.properties[0].values)[i];
                    assert!((speed - xyz(row, 10)).norm() <= TOL, "{what}");
                    let push = vectors(&drawn.properties[1].values)[i];
                    close(0., (push - xyz(row, 13)).norm(), 1e3, &what);
                    close(scalars[i], row[16], 1e3, &what);
                    let flags = model.node_attributes(i).unwrap();
                    let all = [
                        flags.is_colliding,
                        flags.is_boundary,
                        flags.is_fluid,
                        flags.is_requiring_bonds,
                    ];
                    assert_eq!(all.map(|f| f64::from(u8::from(f))), row[17..21], "{what}");
                    checked += 1;
                }
                if scene != 3 {
                    let mut every = BondVisual::new(0);
                    assert!(every.draw_broken && !every.draw_unbroken && !every.draw_fractured);
                    check_bonds(&model, every, &rows(2));
                    every.draw_unbroken = true;
                    every.draw_fractured = true;
                    check_bonds(&model, every, &rows(3));
                    assert_eq!([rows(2).len() as f64, rows(3).len() as f64], head[4..6]);
                }
                if scene == 1 {
                    for (kind, colliding) in [(5, true), (6, false)] {
                        let mut some = v.clone();
                        some.draw_colliding = colliding;
                        some.draw_noncolliding = !colliding;
                        let nodes = some.glyphs(&model).unwrap().nodes;
                        let expected: Vec<_> = rows(kind).iter().map(|r| r[3] as usize).collect();
                        assert_eq!(nodes, expected);
                    }
                }
                for row in rows(7) {
                    let pair = (row[3] as usize, row[4] as usize);
                    let k = model
                        .bonds()
                        .iter()
                        .position(|b| (b.a, b.b) == pair)
                        .unwrap();
                    let bond = &model.bonds()[k];
                    let state = match (bond.fractured, bond.broken) {
                        (_, true) => 2.,
                        (true, false) => 1.,
                        _ => 0.,
                    };
                    assert_eq!(state, row[6], "scene {scene} step {step} bond {pair:?}");
                    close(densities[k], row[5], 1e7, "force density");
                }
                if step == 0 {
                    let meta = rows(4);
                    assert_eq!(meta.len(), drawn.properties.len());
                    for (p, row) in drawn.properties.iter().zip(meta) {
                        assert_eq!(p.range.name, names[row[4] as usize]);
                        assert_eq!([p.range.min, p.range.max], row[5..7]);
                    }
                }
            }
        }
    }
    assert_eq!(checked, 2 * 18 * (13 + 5 + 9 + 9 + 4));
}

#[test]
fn documented_glyphs_show_true_accelerations_colors_and_ranges() {
    // Two free nodes of 1 kg joined by a spring of 100 N/m stretched by
    // 0.1 m: accelerations +10 and -10 m/s2.
    let node = |x: f64| Node {
        position: Vec3::X * x,
        velocity: Vec3::ZERO,
        volume: 0.5,
        fixed: false,
        boundary: false,
    };
    let springs = Springs {
        density: 2.,
        stiffness: 100.,
        damping: 0.,
        max_stretch: Some(0.5),
    };
    let mut model = System::new_springs(vec![node(0.), node(1.)], springs, 1., Vec3::ZERO).unwrap();
    model.step(0.1, &[Vec3::X * -5., Vec3::X * 5.]).unwrap();
    assert!((model.accelerations()[1] - Vec3::X * 5.).norm() < 1e-12);
    model.step(0.1, &[]).unwrap();
    // Extension 0.1 m, tension 10 N, over the volumes 0.25 m6: 40 N/m6.
    assert!((model.accelerations()[0] - Vec3::X * 10.).norm() < 1e-9);
    let mut v = NodeVisual::new(0);
    v.attach(Field::Acceleration, Field::Acceleration.range())
        .unwrap();
    let shown = v.glyphs(&model).unwrap();
    assert_eq!(vectors(&shown.properties[0].values), model.accelerations());
    let Glyphs::Points(points) = shown.glyphs else {
        panic!()
    };
    assert_eq!(points[0].1, Color::WHITE);
    let before = model.nodes()[1].position.x - model.nodes()[0].position.x - 1.;
    let density = model.force_densities(false).unwrap()[0];
    assert!((density - 100. * before / 0.25).abs() < 1e-9);

    // A liquid shows the given color and leaves the acceleration range.
    let liquid = Liquid {
        density: 1000.,
        viscosity: 0.,
        pressure_stiffness: 1.,
        compiled_quirks: false,
    };
    let water = System::new_liquid(vec![node(0.), node(1.)], liquid, 1.5, Vec3::ZERO).unwrap();
    let mut v = NodeVisual::new(0);
    v.color = Some(Color::new(0., 0., 1.));
    v.attach(Field::Density, Field::Density.range()).unwrap();
    let shown = v.glyphs(&water).unwrap();
    assert_eq!(shown.properties[0].range, Field::Density.range());
    let Glyphs::Points(points) = shown.glyphs else {
        panic!()
    };
    assert_eq!(points[0].1, Color::new(0., 0., 1.));
    v.color = None;
    let Glyphs::Points(points) = v.glyphs(&water).unwrap().glyphs else {
        panic!()
    };
    assert_eq!(points[0].1, Color::new(1., 0., 0.));
    // The compiled AttachDensity needs an attached acceleration.
    v.compiled_quirks = true;
    assert_eq!(v.glyphs(&water).unwrap_err(), Error::InvalidInput);
    v.attach(Field::Acceleration, Field::Acceleration.range())
        .unwrap();
    assert_eq!(v.glyphs(&water).unwrap_err(), Error::InvalidInput);
}

#[test]
fn implicit_and_linear_bonds_report_the_force_they_carry() {
    // Two nodes of volume 1 m3 stretched by 0.1 m at rest length 1 m: the
    // family volume is 2, the stiffness 6 E (1/2 + 1/2) = 6 E.
    for scene in [1, 2] {
        let mut nodes = vec![cloud(0., 0)[1]; 2];
        for (i, n) in nodes.iter_mut().enumerate() {
            n.position = Vec3::X * i as f64;
            n.volume = 1.;
        }
        let part = Part {
            matter: matter(scene),
            nodes: vec![0, 1],
            horizon: None,
        };
        let mut model =
            System::new_composite(nodes, vec![1.; 2], vec![part], 1., Vec3::ZERO).unwrap();
        model.step(1e-3, &[Vec3::ZERO, Vec3::X * 1e4]).unwrap();
        let force = model.response().forces[0].x;
        let density = model.force_densities(false).unwrap()[0];
        let x = model.nodes()[1].position.x - model.nodes()[0].position.x - 1.;
        assert!(x > 1e-3);
        assert_eq!(model.force_densities(true).unwrap(), [0.]);
        if scene == 1 {
            // K = 6 E, damped by 0.002 s times the separation speed.
            let speed = model.nodes()[1].velocity.x - model.nodes()[0].velocity.x;
            assert!((density - 6. * 2e4 * (x + 0.002 * speed)).abs() < 1e-7 * density);
        } else {
            assert!((density - force).abs() < 1e-9 * force);
        }
    }
}

#[test]
fn broken_bonds_stay_visible_on_request() {
    let mut model = system(0, true);
    for _ in 0..12 {
        model.step(DT, &[]).unwrap();
    }
    let broken = model.damage().broken;
    let mut v = BondVisual::new(0);
    let fresh = v.glyphs(&model).unwrap().bonds.len();
    assert!(fresh < broken);
    v.keep_broken = true;
    let all = v.glyphs(&model).unwrap().bonds;
    assert_eq!(all.len(), broken);
    let half = v.glyphs_in(&model, 0..30).unwrap().bonds;
    let rest = v.glyphs_in(&model, 30..usize::MAX).unwrap().bonds;
    assert_eq!([half, rest].concat(), all);
    v.draw_broken = false;
    assert_eq!(v.glyphs(&model).unwrap().bonds, []);
}

#[test]
fn invalid_visuals_are_rejected() {
    let model = system(0, true);
    assert!(NodeVisual::new(1).glyphs(&model).is_err());
    assert!(BondVisual::new(1).glyphs(&model).is_err());
    for field in [Field::Dilation, Field::Density] {
        let mut v = NodeVisual::new(0);
        v.attach(field, field.range()).unwrap();
        assert_eq!(v.glyphs(&model).unwrap_err(), Error::InvalidInput);
    }
    let mut v = NodeVisual::new(0);
    v.attach(Field::Velocity, Field::Velocity.range()).unwrap();
    let before = v.clone();
    let range = |min, max| Range {
        name: String::new(),
        min,
        max,
    };
    assert!(v.attach(Field::Velocity, range(0., 1.)).is_err());
    assert!(v.attach(Field::Acceleration, range(f64::NAN, 1.)).is_err());
    assert!(v
        .attach(Field::Acceleration, range(0., f64::INFINITY))
        .is_err());
    assert_eq!(v, before);
}

#[test]
fn volume_size_is_kept_and_checked() {
    let mut model = system(0, true);
    assert_eq!(model.node_attributes(3).unwrap().volume_size, 0.01);
    let state = model.clone();
    for (i, size) in [(18, 1.), (0, 0.), (0, -1.), (0, f64::NAN)] {
        assert_eq!(model.set_volume_size(i, size), Err(Error::InvalidInput));
    }
    assert_eq!(model, state);
    model.set_volume_size(3, 0.1).unwrap();
    assert_eq!(model.node_attributes(3).unwrap().volume_size, 0.1);
    assert_eq!(model.nodes(), state.nodes());
    assert!(model.node_attributes(18).is_none());
}
