//! `SphView` against `ChSphVisualizationVSG.cpp` with stand-in headers for the visual system and the fluid system
//! (src/tests/rust/sph-view.sh).
use chrono_rs::{
    color::{Color, Colormap},
    dem::view::Component,
    geometry::Aabb,
    math::{Frame, Quat, Vec3, Vec3f},
    mbs_yaml::sph::{ReadOptions, SphDescription, SphVisual},
    render::{view::srgb_to_linear, Material, Scene},
    sph::{output::Counts, view::*},
};

// Bounds, with the largest measured error beside each.
const POSITION: f64 = 0.; // 0
const BOX: f64 = 1e-15; // 8.9e-16
                        // The colormap tables of the port hold their abscissas in f32, the C++ in f64.
const COLOR: f64 = 5e-7; // 1.5e-7
const SHADER: f64 = 2e-6; // 1.4e-6

fn rows() -> Vec<Vec<f64>> {
    (include_str!("sph-view.csv").lines())
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn xyz(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn quat(v: &[f64]) -> Quat {
    Quat::new(v[0], v[1], v[2], v[3])
}

fn rgb(c: Color) -> [f64; 3] {
    [c.r, c.g, c.b].map(f64::from)
}

fn color(v: &[f64]) -> Color {
    Color::new(v[0] as f32, v[1] as f32, v[2] as f32)
}

fn check(error: &mut f64, bound: f64, a: &[f64], b: &[f64]) {
    assert_eq!(a.len(), b.len());
    for (a, b) in a.iter().zip(b) {
        *error = error.max((a - b).abs());
        assert!((a - b).abs() <= bound, "{a} {b}");
    }
}

fn scalar(kind: usize, range: [f64; 2], v: &[f64], bimodal: bool) -> Option<ScalarColor> {
    match kind {
        1 => ScalarColor::height(range, xyz(v)),
        2 => ScalarColor::new(
            [
                ColorMode::VelocityX,
                ColorMode::VelocityY,
                ColorMode::VelocityZ,
                ColorMode::VelocityMag,
            ][v[3] as usize],
            range,
        ),
        3 => ScalarColor::new(ColorMode::Density, range),
        4 => ScalarColor::pressure(range, bimodal),
        _ => None,
    }
}

/// The state and the view of the scene whose rows start with `rows[0]`, the header.
fn scene(rows: &[&Vec<f64>]) -> (SphState, SphView) {
    let s = &rows[0][2..];
    let of = |code: f64| rows.iter().filter(move |r| r[1] == code).map(|r| &r[2..]);
    let single = |at: usize| of(1.).map(|r| xyz(&r[at..]).into()).collect::<Vec<Vec3f>>();
    let count = |k: usize| s[28 + k] as usize;
    let state = SphState {
        markers: Markers {
            positions: single(1),
            velocities: single(4),
            properties: single(7),
            counts: Counts {
                fluid: count(0),
                walls: count(1),
                bodies: count(2),
                meshes: count(3),
            },
        },
        spacing: s[0],
        time: s[20],
        free_flow_duration: s[21],
        domain: Aabb {
            min: xyz(&s[22..]),
            max: xyz(&s[25..]),
        },
        bodies: of(2.)
            .map(|r| ActiveBox {
                body: xyz(r),
                bounds: Aabb {
                    min: xyz(&r[7..]),
                    max: xyz(&r[10..]),
                },
                tag: r[13] as i32,
            })
            .collect(),
    };
    let mut view = SphView::new();
    for (kind, c) in [CloudTag::BceRigid, CloudTag::BceFlex]
        .into_iter()
        .zip(SphView::COMPILED_BODY_COLORS)
    {
        view.set_marker_color(kind, c);
    }
    let coloring = scalar(s[1] as usize, [s[2], s[3]], &s[4..], s[8] == 1.);
    view.set_sph_color(
        coloring.map(|c| Box::new(c) as Box<dyn MarkerColor>),
        Colormap::ALL[s[9] as usize],
    );
    let planes = |mode: f64| {
        let planes = of(3.).map(|r| (xyz(r), xyz(&r[3..]))).collect();
        (mode > 0.)
            .then(|| MarkerVisibility::Planes(MarkerPlanes::new(planes, mode == 2.).unwrap()))
    };
    view.set_sph_visibility(planes(s[10]));
    view.set_bce_visibility(planes(s[11]));
    for (k, kind) in CloudTag::ALL.into_iter().enumerate() {
        view.enable_markers(kind, s[32 + k] == 1.);
    }
    view.enable_active_boxes(s[36] == 1., Color::WHITE);
    (state, view)
}

fn frame(s: &[f64]) -> Option<Frame> {
    (s[12] == 1.).then(|| Frame::new(xyz(&s[13..]), quat(&s[16..])))
}

fn text(v: &[f64]) -> String {
    v.iter().map(|&c| char::from(c as u8)).collect()
}

#[test]
fn clouds_colors_and_boxes_equal_the_compiled_view() {
    let rows = rows();
    let (mut position, mut boxed, mut colored) = (0., 0., 0.);
    let (mut markers, mut boxes, mut hidden) = (0, 0, 0);
    for id in 0..9 {
        let own: Vec<_> = rows.iter().filter(|r| r[0] == id as f64).collect();
        let of = |code: f64| own.iter().filter(move |r| r[1] == code).map(|r| &r[2..]);
        let (state, mut view) = scene(&own);
        if id == 1 {
            // This scene sets the four colors; the C++ ignores that of the fluid.
            for (kind, c) in CloudTag::ALL.into_iter().zip([
                [0.1, 0.4, 0.65],
                [0.1, 0.2, 0.3],
                [0.4, 0.5, 0.6],
                [0.7, 0.8, 0.9],
            ]) {
                view.set_marker_color(kind, color(&c));
            }
        }
        // Before the first image the C++ places the boxes without the frame of the markers.
        let compare = |view: &SphView, stage: f64, error: &mut f64| {
            let wires = view.wire_boxes(&state);
            let expected: Vec<_> = of(14.).filter(|r| r[0] == stage).collect();
            assert_eq!(wires.len(), expected.len());
            for (b, r) in wires.iter().zip(&expected) {
                assert_eq!((f64::from(b.tag), b.visible), (r[1], r[15] == 1.));
                let (p, h, q) = (b.frame.position, b.half_size, b.frame.rotation);
                check(
                    error,
                    BOX,
                    &[p.x, p.y, p.z, h.x, h.y, h.z, q.w, q.x, q.y, q.z],
                    &r[2..12],
                );
                assert_eq!(rgb(b.color), r[12..15]);
            }
            expected.len()
        };
        boxes += compare(&view, 0., &mut boxed);
        assert!(view.set_markers_frame(frame(&own[0][2..])));
        boxes += compare(&view, 1., &mut boxed);

        let clouds = view.clouds(&state).unwrap();
        for r in of(10.) {
            let k = r[0] as usize;
            let radius = SphView::marker_radius(CloudTag::ALL[k], state.spacing);
            assert_eq!((clouds[k].len() as f64, radius), (r[1], r[2]));
            assert_eq!(view.markers_enabled(CloudTag::ALL[k]), r[6] == 1.);
            if k > 0 || view.color_mode() == ColorMode::None {
                assert!(clouds[k].iter().all(|p| rgb(p.color) == r[3..6]));
            }
        }
        for r in of(12.) {
            let p = &clouds[r[0] as usize][r[1] as usize];
            let x = p.frame.position;
            check(&mut position, POSITION, &[x.x, x.y, x.z], &r[2..5]);
            assert_eq!(p.visible, r[5] == 1.);
            hidden += usize::from(!p.visible);
            if r[6] >= 0. {
                check(&mut colored, COLOR, &rgb(p.color), &r[6..9]);
            }
            markers += 1;
        }
        let bar = view.color_bar();
        assert_eq!(bar.is_some(), of(11.).count() == 1);
        if let (Some(bar), Some(r)) = (bar, of(11.).next()) {
            assert_eq!(
                (bar.data_range(), bar.is_bimodal()),
                ([r[0], r[1]], r[3] == 1.)
            );
            assert_eq!(
                (view.colormap() as usize as f64, bar.title()),
                (r[2], text(&r[4..]).as_str())
            );
        }
        assert_eq!(
            f64::from(view.color_mode() as u32),
            of(13.).next().unwrap()[0]
        );

        view.set_active_box_visibility(false, 8);
        boxes += compare(&view, 2., &mut boxed);
        view.set_active_box_visibility(true, -1);
        boxes += compare(&view, 3., &mut boxed);
    }
    println!("sph view: position {position:e}, box {boxed:e}, color {colored:e}");
    assert_eq!((markers, boxes), (319, 108));
    assert!(hidden > 30 && hidden < markers - 30, "{hidden}");
}

#[test]
fn colors_equal_those_of_the_shader() {
    // fsiParticleColor.comp computes the same colors on the GPU, in linear space.
    let (mut error, mut count) = (0., 0);
    for r in rows().iter().filter(|r| r[0] == 20.) {
        let (mode, v) = (ColorMode::ALL[r[5] as usize], r[6] as f32);
        let range = [r[1], r[2]];
        let c = if r[3] == 1. {
            ScalarColor::pressure(range, true)
        } else {
            ScalarColor::new(mode, range)
        };
        let markers = Markers {
            positions: vec![Vec3f([0., 0., v])],
            velocities: vec![Vec3f([v; 3])],
            properties: vec![Vec3f(if mode == ColorMode::Density {
                [v, 0., 0.]
            } else {
                [0., v, 0.]
            })],
            counts: Counts::default(),
        };
        // The norm of (v, v, v) is not the speed v of the shader input.
        let markers = if mode == ColorMode::VelocityMag {
            Markers {
                velocities: vec![Vec3f([v, 0., 0.])],
                ..markers
            }
        } else {
            markers
        };
        let color = c.unwrap().color(0, &markers, Colormap::ALL[r[4] as usize]);
        check(
            &mut error,
            SHADER,
            &[color.r, color.g, color.b].map(|c| f64::from(srgb_to_linear(c))),
            &r[7..10],
        );
        count += 1;
    }
    println!("sph view shader: {error:e}");
    assert_eq!(count, 200);
}

/// The text as the block `visualization` of a simulation file.
fn visualization(text: &str) -> String {
    let lines: String = text.lines().map(|l| format!("  {l}\n")).collect();
    if text.is_empty() {
        lines
    } else {
        format!("visualization:\n{lines}")
    }
}

fn description(text: &str) -> SphDescription {
    let block = visualization(text);
    let sim = format!("chrono-version: 11.0\ntype: SPH\nmodel: m.yaml\nsolver: s.yaml\n{block}");
    let model = "chrono-version: 11.0\nmodel:\n  physics_problem: CFD\n  geometry_type: CARTESIAN\n  fluid_domain:\n    dimensions: [1, 1, 1]\n";
    let read = |name: &str| match name {
        "m.yaml" => Some(model.to_string()),
        "s.yaml" => Some("chrono-version: 11.0\n".to_string()),
        _ => None,
    };
    SphDescription::load("x/sim.yaml", &sim, &read, ReadOptions::default()).unwrap()
}

fn settings(text: &str) -> SphVisual {
    description(text).sph_visual
}

#[test]
fn settings_equal_the_compiled_ones() {
    let rows = rows();
    let row = |code: f64, id: f64| rows.iter().find(|r| r[0] == code && r[1] == id).unwrap();
    for id in 0..6 {
        let yaml = text(&row(23., id as f64)[2..]);
        let mut s = if yaml.is_empty() {
            SphVisual::default()
        } else {
            settings(&yaml)
        };
        let r = &row(21., id as f64)[2..];
        // The schema documents walls that are shown and the map JET; the C++ hides the walls and takes FAST.
        if id != 1 {
            assert!(s.bndry_bce_markers);
            s.bndry_bce_markers = false;
        }
        if id < 2 {
            assert_eq!((s.color_map, r[5]), ("JET", 4.));
        } else {
            assert_eq!(s.color_map, Colormap::ALL[r[5] as usize].type_name());
        }
        let shown = [
            s.sph_markers,
            s.bndry_bce_markers,
            s.rigid_bce_markers,
            s.flex_bce_markers,
            s.active_boxes,
        ];
        assert_eq!(shown.map(|b| f64::from(u8::from(b))), r[..5]);
        assert_eq!(
            (
                s.splashsurf.is_some(),
                s.splashsurf.unwrap_or([1.5, 0.5, 0.6])
            ),
            (r[6] == 1., [r[7], r[8], r[9]])
        );
        let view = SphView::from_settings(&s).unwrap();
        for (k, kind) in CloudTag::ALL.into_iter().enumerate() {
            assert_eq!(view.markers_enabled(kind), shown[k]);
        }
        let bar = view
            .color_bar()
            .map(|c| (c.data_range(), c.is_bimodal(), c.title().to_string()));
        let expected = (r.len() > 17).then(|| ([r[10], r[11]], r[12] == 1., text(&r[17..])));
        assert_eq!(bar, expected);
        assert_eq!(
            (
                !s.planes.is_empty() && s.planes_sph,
                !s.planes.is_empty() && s.planes_bce
            ),
            (r[13] == 1., r[14] == 1.)
        );
        if r[16] >= 0. {
            assert_eq!(
                (s.planes.len() as f64, f64::from(u8::from(s.planes_all))),
                (r[15], r[16])
            );
        }
        assert_eq!(settings_text(&s), text(&row(22., id as f64)[2..]));
    }
    let s = SphVisual {
        color_type: "PRESSURE",
        color_range: Some([1., 2.]),
        bimodal: true,
        ..SphVisual::default()
    };
    assert!(SphView::from_settings(&s).is_none());
    assert!(SphView::from_settings(&SphVisual {
        bimodal: false,
        ..s.clone()
    })
    .is_some());
    assert!(SphView::from_settings(&SphVisual {
        color_range: None,
        ..s
    })
    .is_none());
}

#[test]
fn defaults_are_the_documented_ones_and_bad_input_is_rejected() {
    let rows = rows();
    let own: Vec<_> = rows.iter().filter(|r| r[0] == 0.).collect();
    let (state, _) = scene(&own);
    let mut view = SphView::new();
    assert_eq!(
        CloudTag::ALL.map(|k| view.markers_enabled(k)),
        [true, false, true, true]
    );
    let clouds = view.clouds(&state).unwrap();
    let first: Vec<_> = clouds.iter().map(|c| c[0].color).collect();
    let documented = [
        [0.1, 0.4, 0.65],
        [0.65, 0.3, 0.03],
        [0.1, 0.6, 0.3],
        [0.4, 0.1, 0.65],
    ];
    assert_eq!(first, documented.map(|c| color(&c)));
    assert!(view.wire_boxes(&state).iter().all(|b| !b.visible));
    assert!(view.color_bar().is_none());

    let nan = f64::NAN;
    let height = ScalarColor::height([0., 1.], Vec3::new(1., 2., 0.5)).unwrap();
    assert_eq!(height.up_vector(), Vec3f([1., 2., 0.5]));
    assert_eq!(height.component(), None);
    for (mode, component) in [
        (ColorMode::VelocityMag, Component::Norm),
        (ColorMode::VelocityX, Component::X),
        (ColorMode::VelocityY, Component::Y),
        (ColorMode::VelocityZ, Component::Z),
    ] {
        let color = ScalarColor::new(mode, [0., 1.]).unwrap();
        assert_eq!(color.component(), Some(component));
        assert_eq!(color.up_vector(), Vec3f([0., 0., 1.]));
    }
    assert!(ScalarColor::new(ColorMode::None, [0., 1.]).is_none());
    assert!(ScalarColor::new(ColorMode::Density, [0., nan]).is_none());
    assert!(ScalarColor::height([0., 1.], Vec3::new(1e300, 0., 0.)).is_none());
    assert!(ScalarColor::pressure([0., 1.], true).is_none());
    assert!(ScalarColor::pressure([-1., 0.], true).is_none());
    assert!(MarkerPlanes::new(vec![(Vec3::ZERO, Vec3::Z); MAX_PLANES], true).is_some());
    assert!(MarkerPlanes::new(vec![(Vec3::ZERO, Vec3::Z); MAX_PLANES + 1], true).is_none());
    assert!(MarkerPlanes::new(vec![(Vec3::ZERO, Vec3::new(nan, 0., 0.))], true).is_none());

    // A callback of the caller, and a color bar that is switched off.
    struct Checker;
    impl MarkerColor for Checker {
        fn title(&self) -> &str {
            "Checker"
        }
        fn data_range(&self) -> [f64; 2] {
            [0., 1.]
        }
        fn color(&self, n: usize, _: &Markers, map: Colormap) -> Color {
            map.sample((n % 2) as f64)
        }
    }
    view.set_sph_color(Some(Box::new(Checker)), Colormap::Fast);
    view.set_sph_visibility(Some(MarkerVisibility::Function(Box::new(|n, all| {
        n + 1 < all.len()
    }))));
    assert_eq!(
        (view.color_mode(), view.color_bar().unwrap().title()),
        (ColorMode::None, "Checker")
    );
    let fluid = &view.clouds(&state).unwrap()[0];
    assert_eq!(fluid[3].color, Colormap::Fast.sample(1.));
    assert_eq!(fluid.iter().filter(|p| !p.visible).count(), 1);
    view.enable_color_bar(false);
    assert!(view.color_bar().is_none());

    // The scene of the renderer.
    let mut scene = Scene::default();
    assert!(!view.render(&mut scene, &state));
    let broken = |change: &dyn Fn(&mut SphState)| {
        let mut s = state.clone();
        change(&mut s);
        s
    };
    for bad in [
        broken(&|s| s.markers.counts.fluid += 1),
        broken(&|s| s.markers.velocities.clear()),
        broken(&|s| s.markers.positions[3].0[1] = f32::INFINITY),
        broken(&|s| s.spacing = 0.),
        broken(&|s| s.time = nan),
        broken(&|s| s.domain.max.x = -1e3),
        broken(&|s| s.bodies[0].body.y = nan),
    ] {
        assert!(view.clouds(&bad).is_none() && !view.attach(&mut scene, &bad));
    }
    assert!(scene.objects().is_empty());
    assert!(view.attach(&mut scene, &state) && !view.attach(&mut scene, &state));
    assert!(!view.set_markers_frame(Some(Frame::new(Vec3::new(nan, 0., 0.), Quat::IDENTITY))));
    view.set_active_box_visibility(true, -1);
    let later = SphState {
        time: 1.,
        ..state.clone()
    };
    assert!(view.render(&mut scene, &later));
    assert_eq!(scene.objects().len(), 4 + 3);
    let visible: Vec<_> = scene.objects().iter().map(|o| o.visible).collect();
    assert_eq!(visible, [true, false, true, true, true, true, true]);
    assert_eq!(
        scene.objects()[5].frame.position,
        view.wire_boxes(&later)[1].frame.position
    );
    let fewer = broken(&|s| s.bodies.truncate(1));
    assert!(!view.render(&mut scene, &fewer));

    // A scene with room for a part of the view stays as it is.
    let mut full = Scene::default();
    while full.add_material(Material::default()).is_some() {}
    let count = full.materials().len();
    let mut view = SphView::new();
    assert!(!view.attach(&mut full, &state));
    // One free place holds the material of the clouds, but not those of the boxes.
    let mut tight = Scene::default();
    for _ in 1..count {
        tight.add_material(Material::default()).unwrap();
    }
    assert!(!view.attach(&mut tight, &state));
    assert_eq!(tight.materials().len(), count - 1);
    assert!(tight.objects().is_empty() && tight.vertices().is_empty());

    // Many settings take the time of a sorted map, not of a list for each tag.
    for tag in 0..1 << 20 {
        view.set_active_box_visibility(tag % 2 == 0, tag);
    }
    let shown = |view: &SphView| {
        view.wire_boxes(&later)
            .iter()
            .map(|b| b.visible)
            .collect::<Vec<_>>()
    };
    let before = shown(&view);
    view.set_active_box_visibility(true, -1);
    assert_ne!(before, shown(&view));
}

#[test]
fn the_state_of_a_system_feeds_the_view() {
    use chrono_rs::sph::{
        problem::Problem,
        run::{BodyState, Config, System},
    };
    let d = description("");
    let (mut problem, props) = Problem::from_description(&d).unwrap();
    let config = Config::from_description(&d, &props).unwrap();
    let (mut system, _) = System::from_problem(&mut problem, config, &props, &[]).unwrap();
    let id = system
        .add_body(
            &[Vec3::ZERO, Vec3::new(0.01, 0., 0.)],
            BodyState {
                position: Vec3::new(0.05, 0.05, 0.3),
                ..BodyState::default()
            },
        )
        .unwrap();
    assert!(SphState::of(&system).bodies.is_empty());
    assert!(system.set_active_domain_body(id, Vec3::splat(-0.1), Vec3::splat(0.2)));
    assert!(system.set_free_flow_duration(0.25));
    let state = SphState::of(&system);
    assert!(state.valid());
    assert_eq!(state.markers.counts, system.counts());
    assert_eq!((state.free_flow_duration, state.spacing), (0.25, config.d0));
    let mut view = SphView::new();
    view.enable_active_boxes(true, Color::WHITE);
    let wires = view.wire_boxes(&state);
    assert_eq!(
        wires.iter().map(|b| (b.tag, b.visible)).collect::<Vec<_>>(),
        [(-1, true), (0, false)]
    );
    assert!((wires[1].frame.position - Vec3::new(0.1, 0.1, 0.35)).norm() < 1e-15);
    assert_eq!(view.clouds(&state).unwrap()[2].len(), 2);
}
