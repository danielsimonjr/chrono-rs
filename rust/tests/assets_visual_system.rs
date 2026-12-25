//! ChVisualSystem as the records of `render::visual_system`, against
//! src/tests/rust/assets-visual-system.sh, which describes the lines of
//! assets-visual-system.txt. Tolerance, declared before the comparison: every number is exact.
use chrono_rs::{
    color::Color,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    render::visual_system::{
        Binding, Content, Grid, SkyMode, SystemInfo, SystemType, VisualSystem, MAX_GRID_LINES,
        MAX_NAME, MAX_RECORDS, MAX_SYSTEMS,
    },
    shaft::Shaft,
};

const TABLE: &str = include_str!("assets-visual-system.txt");

fn rows(prefix: &str) -> Vec<Vec<&'static str>> {
    let rows = TABLE.lines().map(|l| l.split_whitespace().collect());
    let rows: Vec<Vec<_>> = rows.filter(|r: &Vec<_>| r[0] == prefix).collect();
    assert!(!rows.is_empty(), "{prefix}");
    rows
}

fn numbers(cells: &[&str]) -> Vec<f64> {
    cells.iter().map(|c| c.parse().unwrap()).collect()
}

fn info(v: &[f64]) -> SystemInfo {
    SystemInfo {
        time: v[0],
        rtf: v[1],
        bodies: v[2] as u32,
        links: v[3] as u32,
        meshes: v[4] as u32,
        shafts: v[5] as u32,
        states: v[6] as u32,
        constraints: v[7] as u32,
        contacts: v[8] as u32,
    }
}

fn counts(s: &VisualSystem) -> Vec<f64> {
    [
        s.num_bodies(),
        s.num_links(),
        s.num_meshes(),
        s.num_shafts(),
        s.num_states(),
        s.num_constraints(),
        s.num_contacts(),
    ]
    .map(|n| n as f64)
    .to_vec()
}

#[test]
fn enumerations_and_defaults_match_cpp() {
    let types =
        SystemType::ALL.map(|t| vec!["type".into(), t.name().into(), (t as u8).to_string()]);
    assert_eq!(rows("type"), types);
    let sky = SkyMode::ALL.map(|m| vec!["sky".into(), m.name().into(), (m as u8).to_string()]);
    assert_eq!(rows("sky"), sky);

    let named = [
        SystemType::Irrlicht,
        SystemType::Vsg,
        SystemType::OptiX,
        SystemType::None,
    ];
    assert_eq!(SystemType::ALL, named);
    assert_eq!(SkyMode::ALL, [SkyMode::Dome, SkyMode::Box, SkyMode::None]);

    let s = VisualSystem::default();
    assert_eq!((s.kind, s.sky), (SystemType::None, SkyMode::None));
    assert_eq!(rows("image_dir")[0][1], s.image_output().directory);
    assert!(!s.image_output().enabled && !s.verbose);
    // Without a back-end C++ returns -1 for a camera and a model; the records have an ID.
    let row = numbers(&rows("defaults")[0][1..]);
    assert_eq!(f64::from(u8::from(s.is_initialized())), row[0]);
    assert_eq!(f64::from(u8::from(s.run())), row[4]);
    let (p, t) = (s.camera_position(), s.camera_target());
    assert_eq!([p.x, p.y, p.z, t.x, t.y, t.z], row[5..]);
    let mut ours = vec![s.simulation_time(), s.rtf(), s.simulation_rtf(0)];
    ours.extend(counts(&s));
    assert_eq!(ours, numbers(&rows("empty")[0][1..]));
}

#[test]
fn counters_match_cpp() {
    let systems = rows("system");
    let mut s = VisualSystem::default();
    let sizes: Vec<_> = rows("attach").iter().map(|r| numbers(&r[1..])[0]).collect();
    // The last call repeats the second system: it keeps its place and its counters.
    for (key, size) in [0, 1, 2, 1].into_iter().zip(sizes) {
        let row = numbers(&systems[key][2..]);
        let mut alone = VisualSystem::default();
        assert_eq!(alone.attach_system(key as u64, info(&row)), Some(0));
        let mut ours = vec![alone.simulation_time(), alone.simulation_rtf(0)];
        ours.extend(counts(&alone));
        assert_eq!(ours, row);
        let given = if s.systems().len() == 3 {
            SystemInfo::default()
        } else {
            info(&row)
        };
        assert_eq!(s.attach_system(key as u64, given), Some(key));
        assert_eq!(s.systems().len() as f64, size);
    }
    let mut total = vec![s.simulation_time()];
    total.extend(counts(&s));
    assert_eq!(total, numbers(&rows("total")[0][1..]));
    let mut rtfs = s.simulation_rtfs();
    rtfs.push(s.simulation_rtf(3));
    assert_eq!(rtfs, numbers(&rows("rtfs")[0][1..]));
    assert_eq!(s.system(3), None);
}

/// The first system of the generator, built from the rigid world of this crate.
fn world() -> System {
    let mut world = System::new(Vec3::ZERO);
    world.set_sleeping_allowed(true);
    for i in 0..4 {
        let mut body = Body::new(1000., Vec3::new(5. * f64::from(i), 0., 10.)).unwrap();
        body.sleep.asleep = i == 2;
        body.fixed = i == 3;
        world.add_body(body);
    }
    world.add_spring(0, 1, 5., 0., 0.).unwrap();
    world.add_spring(0, 1, 5., 0., 0.).unwrap();
    for fixed in [false, true] {
        let shaft = Shaft {
            fixed,
            ..Shaft::default()
        };
        world.add_shaft(shaft).unwrap();
    }
    assert!(world.set_time(1e-3));
    world
}

#[test]
fn counters_of_a_world_match_cpp() {
    let row = numbers(&rows("system")[0][2..]);
    let host = SystemInfo {
        rtf: row[1],
        constraints: row[7] as u32,
        contacts: row[8] as u32,
        ..SystemInfo::from_system(&world())
    };
    assert_eq!(host, info(&row));
}

/// GetRTF after each Render of the two visual systems A and B.
fn factors(compiled: bool) -> Vec<f64> {
    let mut shared = 0.;
    let mut pair = [VisualSystem::default(), VisualSystem::default()];
    let mut out = Vec::new();
    for row in rows("rtf") {
        let v = numbers(&row[2..4]);
        let s = &mut pair[usize::from(row[1] == "B")];
        let info = SystemInfo {
            time: v[1],
            ..SystemInfo::default()
        };
        let id = s.attach_system(7, info).unwrap();
        s.update_system(id, info).unwrap();
        if compiled {
            s.render_compiled(&mut shared, v[0]).unwrap();
        } else {
            s.render(v[0]).unwrap();
        }
        out.push(s.rtf());
    }
    out
}

#[test]
fn real_time_factor_matches_cpp() {
    let expected: Vec<f64> = rows("rtf").iter().map(|r| numbers(&r[4..])[0]).collect();
    assert_eq!(factors(true), expected);
    // By default each visual system measures its own advance: B from 1.25 s to 2 s in 2 s of
    // wall clock time, and A from 2 s to 3.5 s in 4 s.
    let mut own = expected;
    own[7] = 2. / 0.75;
    own[9] = 4. / 1.5;
    assert_eq!(factors(false), own);
}

#[test]
fn render_rejects_a_bad_clock() {
    let mut s = VisualSystem::default();
    let mut info = SystemInfo {
        time: 1.,
        ..SystemInfo::default()
    };
    s.attach_system(0, info).unwrap();
    s.render(10.).unwrap();
    info.time = 2.;
    s.update_system(0, info).unwrap();
    for clock in [9., f64::NAN, f64::INFINITY] {
        assert_eq!(s.render(clock), None);
        let mut last = 1.;
        assert_eq!(s.render_compiled(&mut last, clock), None);
        assert_eq!((s.rtf(), last), (0., 1.));
    }
    // The clock and the time of the refused calls are not kept.
    s.render(13.).unwrap();
    assert_eq!(s.rtf(), 3.);
    // A factor above the largest number is refused.
    info.time = 2. + f64::EPSILON * 2.;
    s.update_system(0, info).unwrap();
    assert_eq!(s.render(1e300), None);
    assert_eq!(s.rtf(), 3.);
}

#[test]
fn systems_and_bindings() {
    let mut s = VisualSystem::default();
    let bad = |time, rtf| SystemInfo {
        time,
        rtf,
        ..SystemInfo::default()
    };
    for info in [bad(f64::NAN, 0.), bad(0., -1.), bad(0., f64::INFINITY)] {
        assert_eq!(s.attach_system(0, info), None);
    }
    let row = |system, item, model| Binding {
        system,
        item,
        model,
    };
    assert_eq!(s.bind_item(row(0, 1, 2)), None);
    for key in 0..MAX_SYSTEMS {
        assert_eq!(s.attach_system(key as u64, bad(0., 0.)), Some(key));
    }
    assert_eq!(s.attach_system(MAX_SYSTEMS as u64, bad(0., 0.)), None);
    assert_eq!(s.update_system(0, bad(f64::NAN, 0.)), None);
    assert_eq!(s.update_system(MAX_SYSTEMS, bad(0., 0.)), None);
    assert_eq!(s.system(0), Some(&bad(0., 0.)));

    s.bind_all(&[row(1, 5, 9), row(0, 5, 8)]).unwrap();
    let sorted = [row(0, 5, 8), row(1, 5, 9)];
    assert!(s.bindings().eq(sorted));
    assert_eq!(s.bind_all(&[row(0, 1, 1), row(0, 1, 2)]), None);
    assert_eq!(s.bind_all(&[row(MAX_SYSTEMS as u32, 1, 1)]), None);
    assert!(s.bindings().eq(sorted));
    // A new model of a bound item, then a removal that works once.
    s.bind_item(row(0, 5, 7)).unwrap();
    assert!(s.bindings().eq([row(0, 5, 7), row(1, 5, 9)]));
    assert!(s.unbind_item(0, 5) && !s.unbind_item(0, 5));
    assert!(s.bindings().eq([row(1, 5, 9)]));

    let mut all: Vec<_> = (0..=MAX_RECORDS as u32).map(|i| row(0, i, 0)).collect();
    assert_eq!(s.bind_all(&all), None);
    let extra = all.pop().unwrap();
    s.bind_all(&all).unwrap();
    assert_eq!(s.bind_item(extra), None);
    s.bind_item(row(0, 3, 4)).unwrap();
    assert_eq!(s.bindings().len(), MAX_RECORDS);
}

#[test]
fn cameras_grids_and_models() {
    let mut s = VisualSystem::default();
    let (p, q) = (Vec3::new(1., 2., 3.), Vec3::new(4., 5., 6.));
    assert_eq!(s.active_camera(), None);
    assert_eq!(s.update_camera(None, Some(p), None), None);
    assert_eq!(s.add_camera(p, p), None);
    assert_eq!(s.add_camera(f64::NAN * p, q), None);
    assert_eq!(s.add_camera(p, q), Some(0));
    assert_eq!(s.add_camera(q, p), Some(1));
    assert_eq!((s.camera_position(), s.camera_target()), (p, q));
    s.set_active_camera(1).unwrap();
    assert_eq!(s.set_active_camera(2), None);
    assert_eq!((s.camera_position(), s.camera_target()), (q, p));
    s.update_camera(None, Some(Vec3::X), None).unwrap();
    s.update_camera(Some(0), None, Some(Vec3::Y)).unwrap();
    assert_eq!(s.update_camera(None, None, Some(Vec3::X)), None);
    let views: Vec<_> = s.cameras().iter().map(|c| (c.position, c.target)).collect();
    assert_eq!(views, [(p, Vec3::Y), (Vec3::X, p)]);

    // The constructor of C++, ChVisualSystem.cpp, gives this background.
    assert_eq!(s.background(), Color::new(0.1, 0.2, 0.3));
    assert_eq!(s.set_background(Color::new(0., 1.5, 0.)), None);
    assert_eq!(s.background(), Color::new(0.1, 0.2, 0.3));
    s.set_background(Color::new(0., 0.5, 1.)).unwrap();
    assert_eq!(s.background(), Color::new(0., 0.5, 1.));

    // Poses are stored with a unit quaternion.
    let pose = Frame {
        position: p,
        rotation: Quat::new(2., 0., 0., 0.),
    };
    let zero = Frame {
        position: p,
        rotation: Quat::new(0., 0., 0., 0.),
    };
    let unit = Frame::new(p, Quat::IDENTITY);
    let grid = Grid {
        step: [0.5, 1.],
        divisions: [MAX_GRID_LINES, 1],
        frame: pose,
        color: Color::new(0., 0., 0.),
    };
    for bad in [
        Grid {
            step: [0., 1.],
            ..grid
        },
        Grid {
            divisions: [MAX_GRID_LINES + 1, 1],
            ..grid
        },
        Grid {
            divisions: [1, 0],
            ..grid
        },
        Grid {
            frame: zero,
            ..grid
        },
        Grid {
            color: Color::new(0., 0., 2.),
            ..grid
        },
    ] {
        assert_eq!(s.add_grid(bad), None);
    }
    assert_eq!(s.add_grid(grid), Some(0));
    assert_eq!(
        s.grids(),
        [Grid {
            frame: unit,
            ..grid
        }]
    );

    assert_eq!(s.add_visual_model(Content::Model(3), zero), None);
    assert_eq!(s.add_visual_model(Content::Model(3), pose), Some(0));
    let origin = Frame::IDENTITY;
    assert_eq!(s.add_visual_model(Content::Shape(4), origin), Some(1));
    assert_eq!(s.update_visual_model(2, pose), None);
    assert_eq!(s.update_visual_model(1, zero), None);
    s.update_visual_model(1, pose).unwrap();
    let models: Vec<_> = s
        .visual_models()
        .iter()
        .map(|m| (m.content, m.frame))
        .collect();
    assert_eq!(
        models,
        [(Content::Model(3), unit), (Content::Shape(4), unit)]
    );
}

#[test]
fn loop_and_images() {
    let mut s = VisualSystem::default();
    assert!(!s.run());
    assert!(s.initialize() && !s.initialize());
    assert!(s.is_initialized() && s.run());

    assert!(!s.end_scene());
    assert!(s.begin_scene() && !s.begin_scene());
    let pose = Frame::new(Vec3::X, Quat::IDENTITY);
    for length in [0., -1., f64::NAN] {
        assert_eq!(s.render_frame(pose, length), None);
        assert_eq!(s.render_cog_frames(length), None);
    }
    assert_eq!(s.render_frame(pose, 0.5), Some(0));
    s.render_cog_frames(0.25).unwrap();
    assert!(s.end_scene());
    // The records stay for the host until the next image.
    assert_eq!((s.frames()[0].frame, s.frames()[0].length), (pose, 0.5));
    assert_eq!(s.cog_axes(), Some(0.25));
    assert!(s.begin_scene());
    assert!(s.frames().is_empty() && s.cog_axes().is_none());

    for name in ["", "a\0b", &"n".repeat(MAX_NAME + 1)] {
        assert_eq!(s.write_image_to_file(name), None);
        assert_eq!(s.set_image_output_directory(name), None);
    }
    assert_eq!(s.image_output().directory, ".");
    assert_eq!(s.take_image_request(), None);
    s.write_image_to_file(&"n".repeat(MAX_NAME)).unwrap();
    s.write_image_to_file("shot.png").unwrap();
    assert_eq!(s.take_image_request().as_deref(), Some("shot.png"));
    assert_eq!(s.take_image_request(), None);
    // The numbered images start with the second one.
    s.set_image_output_directory("out").unwrap();
    s.set_image_output(true);
    let mut names = Vec::new();
    for clock in 0..3 {
        s.render(f64::from(clock)).unwrap();
        names.extend(s.take_image_request());
    }
    assert_eq!(names, ["out/img_00001.png", "out/img_00002.png"]);

    s.quit();
    assert!(!s.run() && s.is_initialized());
}
