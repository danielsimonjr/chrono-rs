//! `DemView` against UpdateNetwork, InRegion and the colour callbacks of
//! ChDemVisualizationVSG.cpp compiled by dem-view.sh. Points, radii and
//! f32 values must be equal; the Coulomb ratio, a double quotient rounded to
//! f32, too.
use chrono_rs::{
    color::{Color, Colormap},
    dem::{
        record::ContactRecord,
        view::{
            Component, DemView, HeightColor, NetworkColoring, NetworkInput, ParticleColor,
            ParticleVisibility, VelocityColor, DEFAULT_COLOR,
        },
        Dem, Friction, Material,
    },
    geometry::Aabb,
    math::{Vec3, Vec3f},
    render::{plugins::Colors, Scene},
};

fn xyz(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

const COLORINGS: [NetworkColoring; 3] = [
    NetworkColoring::NormalForce,
    NetworkColoring::CoulombRatio,
    NetworkColoring::TangentialDisplacement,
];

#[test]
fn networks_equal_the_compiled_function() {
    let row = |line: &str| -> Vec<f64> { line.split(',').map(|v| v.parse().unwrap()).collect() };
    let rows: Vec<_> = include_str!("dem-view.csv").lines().map(row).collect();
    let (mut scenes, mut segments, mut values) = (0, 0, 0);
    let mut at = 0;
    while rows[at][0] == 0. {
        let s = &rows[at][1..];
        let end = at + rows[at..].iter().position(|r| r[0] == 4.).unwrap();
        let of = |kind: f64| rows[at + 1..end].iter().filter(move |r| r[0] == kind);
        let positions: Vec<Vec3f> = of(1.).map(|r| xyz(&r[1..]).into()).collect();
        let contacts: Vec<_> = of(2.)
            .map(|r| ContactRecord {
                particle: r[1] as usize,
                partner: r[2] as usize,
                boundary: r[3] == 1.,
                normal_force: xyz(&r[4..]),
                tangential_force: xyz(&r[7..]),
                tangential_displacement: xyz(&r[10..]),
                rolling_torque: Vec3::ZERO,
                rolling_velocity: Vec3::ZERO,
                collision_time: 0.,
            })
            .collect();
        let mut view = DemView::new();
        view.set_network_visibility(true);
        assert!(view.set_network_range(COLORINGS[s[0] as usize], [s[1], s[2]]));
        assert!(view.set_network_force_threshold(s[3], s[4] == 1.));
        assert!(view.set_network_radius(s[6]));
        if s[5] == 1. {
            assert!(view.set_network_radius_range([s[7], s[8]], [s[9], s[10]]));
        }
        if s[11] == 1. {
            assert!(view.set_region_slab(xyz(&s[12..]), xyz(&s[15..]), s[18]));
        }
        if s[19] == 1. {
            view.set_region_box(Aabb {
                min: xyz(&s[20..]),
                max: xyz(&s[23..]),
            });
        }
        view.update_network(&NetworkInput {
            contacts: &contacts,
            positions: &positions,
            radius: s[26],
            friction: [s[27], s[28]],
        });
        let expected: Vec<_> = of(3.).collect();
        assert_eq!(view.bonds().len(), expected.len(), "scene {scenes}");
        for (bond, r) in view.bonds().iter().zip(expected) {
            let v: Vec<f32> = r[1..].iter().map(|&v| v as f32).collect();
            assert_eq!(bond.points.concat(), v[..6], "scene {scenes}");
            assert_eq!(bond.value, v[6], "scene {scenes}");
            assert_eq!(bond.radius.unwrap_or(-1.), v[7], "scene {scenes}");
            segments += 1;
        }
        let r = &rows[end];
        assert_eq!(view.network_contacts(), [r[1] as usize, r[2] as usize]);
        let settings = view.network_settings();
        assert_eq!(settings.range, [r[3], r[4]]);
        assert_eq!(settings.radius, [r[5]; 2]);
        scenes += 1;
        at = end + 1;
    }
    for r in &rows[at..] {
        assert_eq!(r[0], 5.);
        let height = HeightColor {
            range: [0., 1.],
            up: xyz(&r[4..]),
        };
        assert_eq!(height.value(xyz(&r[1..]).into()), r[7]);
        let components = [Component::Norm, Component::X, Component::Y, Component::Z];
        for (component, expected) in components.into_iter().zip(&r[11..]) {
            let color = VelocityColor {
                range: [0., 1.],
                component,
            };
            assert_eq!(color.value(xyz(&r[8..]).into()), *expected);
        }
        values += 5;
    }
    assert_eq!((scenes, segments, values), (24, 373, 300));
}

fn grains() -> Dem {
    let corner = Vec3::new(5., 5., 5.);
    let mut d = Dem::new(0.5, 2., 1e4, 1., Vec3::ZERO, -corner, corner).unwrap();
    d.add_particle(Vec3::new(0., 0., 0.), Vec3::new(0., 3., -4.))
        .unwrap();
    d.add_particle(Vec3::new(0.9, 0., 0.), Vec3::ZERO).unwrap();
    d.add_particle(Vec3::new(0., 0., 4.6), Vec3::ZERO).unwrap();
    d
}

struct Stripes;

impl ParticleColor for Stripes {
    fn title(&self) -> &str {
        "Stripes"
    }
    fn data_range(&self) -> [f64; 2] {
        [0., 1.]
    }
    fn color(&self, n: usize, _: &chrono_rs::dem::view::Cloud) -> Color {
        [Color::BLACK, Color::WHITE][n % 2]
    }
}

#[test]
fn grains_take_colors_visibility_and_region() {
    let d = grains();
    let mut view = DemView::new();
    assert!(view.update(&d));
    let shown = view.particles(d.radius());
    assert_eq!(shown.len(), 3);
    assert!(shown.iter().all(|p| p.color == DEFAULT_COLOR && p.visible));
    assert_eq!(
        shown[2].frame.position,
        Vec3::new(0., 0., f64::from(4.6f32))
    );
    assert_eq!(shown[0].scale, Vec3::new(0.5, 0.5, 0.5));
    // The default color applies; the C++ ignores it.
    view.set_default_color(Color::BLACK);
    assert_eq!(view.particles(0.5)[0].color, Color::BLACK);

    let speed = VelocityColor {
        range: [0., 10.],
        component: Component::Norm,
    };
    assert_eq!((speed.title(), speed.data_range()), ("Velocity", [0., 10.]));
    view.set_color(Some(Box::new(speed)), Colormap::Viridis);
    assert_eq!(view.colormap(), Colormap::Viridis);
    assert_eq!(view.color().unwrap().title(), "Velocity");
    assert!(!view.color().unwrap().is_bimodal());
    let expected = Colormap::Viridis.sample(0.5);
    assert_eq!(view.particles(0.5)[0].color, expected);
    let height = HeightColor {
        range: [0., 4.6],
        up: Vec3::Z,
    };
    assert_eq!((height.title(), height.data_range()), ("Height", [0., 4.6]));
    view.set_color(Some(Box::new(height)), Colormap::Jet);
    assert_eq!(view.particles(0.5)[0].color, Colormap::Jet.sample(0.));
    view.set_color(Some(Box::new(Stripes)), Colormap::Jet);
    assert_eq!(view.particles(0.5)[1].color, Color::WHITE);

    // The callback and the region both hide grains; the region only on
    // request.
    let hide_second: ParticleVisibility =
        Box::new(|n, cloud| n != 1 || cloud.positions[n].0[0] < 0.);
    view.set_visibility(Some(hide_second));
    let visible =
        |v: &DemView| -> Vec<bool> { v.particles(0.5).iter().map(|p| p.visible).collect() };
    assert_eq!(visible(&view), [true, false, true]);
    assert!(view.set_region_slab(Vec3::ZERO, 2. * Vec3::Z, 1.));
    assert_eq!(visible(&view), [true, false, true]);
    view.set_region_particle_filtering(true);
    assert_eq!(visible(&view), [true, false, false]);
    assert!(!view.set_region_slab(Vec3::ZERO, Vec3::ZERO, 1.));
    assert!(!view.set_region_slab(Vec3::ZERO, Vec3::Z, f64::NAN));
    assert!(view.in_region(Vec3::Z) && !view.in_region(1.01 * Vec3::Z));
    view.clear_region();
    assert_eq!(visible(&view), [true, false, true]);
}

#[test]
fn a_scene_shows_the_grains_and_the_network() {
    let mut d = grains();
    let material = Material {
        young: 1e6,
        poisson: 0.3,
        restitution: 1.,
    };
    assert!(d.set_materials(material, material, 0.4));
    let mut scene = Scene::default();
    let mut view = DemView::new();
    assert!(!view.render(&mut scene, &d));
    assert_eq!(view.network_capacity(10), 1024);
    assert_eq!(view.network_capacity(1000), 6000);
    assert_eq!(view.network_capacity(1 << 30), 2_000_000);
    view.set_network_capacity(1);
    assert!(view.attach(&mut scene, &d));
    assert!(!view.attach(&mut scene, &d));
    // Hidden: no counts, and no warning about contacts.
    d.step(1e-6).unwrap();
    assert!(view.render(&mut scene, &d) && view.update(&d));
    assert_eq!(view.network_contacts(), [0, 0]);
    assert_eq!(view.network_segments(), [0, 0]);
    let visible: Vec<_> = scene.objects().iter().map(|o| o.visible).collect();
    assert_eq!(visible, [true, false, false]);
    // Shown without records: the update reports it.
    view.set_network_visibility(true);
    assert!(!view.update(&d));
    d.set_recording_contact_info(true);
    d.step(1e-6).unwrap();
    assert!(view.render(&mut scene, &d));
    // The pair and the contact of grain 2 with the upper wall, of which one
    // segment fits.
    assert_eq!(view.network_contacts(), [2, 2]);
    assert_eq!(view.network_segments(), [1, 1]);
    let [pair, wall] = view.bonds() else {
        panic!("{:?}", view.bonds())
    };
    assert!((pair.points[1][0] - 0.9).abs() < 1e-5);
    // The normal force points down, so the segment ends one radius above.
    assert!((wall.points[1][2] - 5.1).abs() < 1e-5);
    view.enable_particles(false);
    view.set_network_lines(true);
    view.set_network_color_ramp(Color::BLACK, Color::WHITE);
    assert!(view.render(&mut scene, &d));
    let settings = view.network_settings();
    assert!(settings.lines);
    assert_eq!(settings.colors, Colors::Ramp(Color::BLACK, Color::WHITE));
    view.set_network_colormap(Colormap::Fast);
    assert_eq!(view.network_settings().colors, Colors::Map(Colormap::Fast));
    let visible: Vec<_> = scene.objects().iter().map(|o| o.visible).collect();
    assert_eq!(visible, [false, true, true]);
    // A range that is set stays with its quantity.
    assert!(view.set_network_range(NetworkColoring::NormalForce, [1., 2.]));
    view.set_network_coloring(NetworkColoring::CoulombRatio);
    view.update(&d);
    assert_eq!(view.network_settings().range, [0., 1.]);
    view.set_network_coloring(NetworkColoring::NormalForce);
    view.update(&d);
    assert_eq!(view.network_settings().range, [1., 2.]);
    for bad in [f64::NAN, f64::INFINITY] {
        assert!(!view.set_network_range(NetworkColoring::NormalForce, [0., bad]));
        assert!(!view.set_network_radius(bad));
        assert!(!view.set_network_radius_range([0., bad], [0., 1.]));
        assert!(!view.set_network_force_threshold(bad, false));
    }
}

#[test]
fn friction_of_both_laws_sets_the_coulomb_ratio() {
    let mut d = grains();
    d.set_recording_contact_info(true);
    assert!(d.set_friction(Friction {
        coefficient: 0.25,
        stiffness: 1e6,
        damping: 0.,
    }));
    // The first grain slides on the second: the ratio is one.
    d.step(1e-4).unwrap();
    let mut view = DemView::new();
    view.set_network_visibility(true);
    view.set_network_coloring(NetworkColoring::CoulombRatio);
    assert!(view.update(&d));
    let [bond] = view.bonds() else {
        panic!("{:?}", view.bonds())
    };
    assert!((bond.value - 1.).abs() < 1e-6, "{}", bond.value);
}
