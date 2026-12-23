//! The output side of the suspension test rigs: the parts shown and written, the plot rows and files, the shapes and the
//! terrain, against the compiled rigs (src/tests/rust/suspension-rig-outputs.sh).
use chrono_rs::{
    json::Value,
    math::Vec3,
    mbs_yaml::utils::VisualizationType,
    vehicle_core::record::VehicleRecord,
    wheel::Side,
    wheeled::{
        RigPlot, RigPlotSample, RigVisualization, SuspensionRigAxle, SuspensionRigKind,
        SuspensionRigSpec, SuspensionTestRig,
    },
};

// Declared before the comparison: rounding of the few sums, and of the C++ quaternion of a cylinder.
const LENGTH: f64 = 1e-14;
const SIDES: [Side; 2] = [Side::Left, Side::Right];

fn rows(kind: f64, rig: usize) -> Vec<Vec<f64>> {
    include_str!("suspension-rig-outputs.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == kind && r[1] == rig as f64)
        .collect()
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn build(id: usize) -> SuspensionTestRig {
    let r = &rows(0., id)[0];
    let axle = SuspensionRigAxle {
        spindle: [v3(&r[2..]), v3(&r[5..])],
        tire_radius: r[8],
    };
    let kind = [SuspensionRigKind::Platform, SuspensionRigKind::Pushrod][id];
    SuspensionTestRig::new(kind, &[axle], 0.15, 0.5).unwrap()
}

fn sample(r: &[f64]) -> RigPlotSample {
    let forces = r[15] as usize;
    assert_eq!(r.len(), 17 + forces + r[16] as usize);
    RigPlotSample {
        time: r[3],
        input: r[4],
        displacement: r[5],
        actuator_force: r[6],
        spindle: v3(&r[7..]),
        velocity: v3(&r[10..]),
        travel: r[13],
        camber: r[14],
        forces: r[17..17 + forces].to_vec(),
        torques: r[17 + forces..].to_vec(),
    }
}

#[test]
fn plot_files_match_cpp() {
    for id in 0..2 {
        // Every step passes through the test for a due row; the file has one row in ten of them.
        let mut plot = RigPlot::new(1, 0.01).unwrap();
        let mut steps = rows(2., id).into_iter().peekable();
        let delay = build(id).delay();
        let mut count = 0.;
        // Chrono adds the step to its time 750 times.
        let mut time = 0.;
        for s in 0..750 {
            time += 1e-3;
            // The driver holds the time of its last call, before the step.
            let started = time - 1e-3 > delay;
            if let Some(r) = steps.next_if(|r| r[2] == f64::from(s)) {
                assert_eq!((time, started), (r[3], r[4] == 1.), "step {s}");
                count += f64::from(u8::from(plot.due(time, r[4] == 1.)));
                assert_eq!(count, r[5], "rig {id}, step {s}");
            } else {
                assert!(!plot.due(time, started));
            }
        }
        assert_eq!(count, 24.);

        let samples = rows(3., id);
        assert_eq!(samples.len(), 48);
        for pair in samples.as_chunks::<2>().0 {
            assert_eq!([pair[0][2], pair[1][2]], [0., 1.]);
            plot.collect(&[[sample(&pair[0]), sample(&pair[1])]])
                .unwrap();
        }
        let files = plot.files("plot");
        assert_eq!(
            [&*files[0].0, &*files[1].0],
            ["plot_0_L.txt", "plot_0_R.txt"]
        );
        let lines: Vec<Vec<&str>> = include_str!("suspension-rig-outputs.csv")
            .lines()
            .map(|l| l.split(',').collect())
            .filter(|l: &Vec<&str>| l[0] == "4" && l[1] == id.to_string())
            .collect();
        assert_eq!(lines.len(), 48);
        for (side, (_, text)) in files.iter().enumerate() {
            let want: String = lines
                .iter()
                .filter(|l| l[2] == side.to_string())
                .map(|l| l[4..].join(" ") + " \n")
                .collect();
            assert_eq!(*text, want, "rig {id} side {side}");
        }
    }
    let mut plot = RigPlot::new(2, 0.).unwrap();
    assert!(plot.collect(&[Default::default()]).is_none());
    assert!(plot.files("p").iter().all(|(_, text)| text.is_empty()));
    assert!(plot.collect(&vec![Default::default(); 2]).is_some());
    for (axles, step) in [(0, 0.1), (65, 0.1), (1, -1.), (1, f64::NAN)] {
        assert!(RigPlot::new(axles, step).is_none());
    }
}

#[test]
fn plot_text_stays_bounded() {
    // 64 axles with 64 forces and 64 torques a side: about 3.3 kB a line and
    // 0.43 MB a row, so 200 rows would take 86 MB without the byte bound.
    let side = RigPlotSample {
        time: -1.2345678901234567e-300,
        forces: vec![-1.2345678901234567e-300; 64],
        torques: vec![-1.2345678901234567e-300; 64],
        ..Default::default()
    };
    let samples = vec![[side.clone(), side]; 64];
    let mut plot = RigPlot::new(64, 0.).unwrap();
    for _ in 0..200 {
        assert!(plot.collect(&samples).is_some());
    }
    let files = plot.files("p");
    let total: usize = files.iter().map(|(_, text)| text.len()).sum();
    assert!(total <= RigPlot::MAX_BYTES, "{total} bytes");
    let lines = files[0].1.lines().count();
    assert!(lines > 0 && files.iter().all(|(_, t)| t.lines().count() == lines));
}

#[test]
fn shapes_and_terrain_match_cpp() {
    for id in 0..2 {
        let mut rig = build(id);
        let shapes = rows(1., id);
        let mut count = 0;
        for side in SIDES {
            let found = rig.shapes(0, side).unwrap();
            for on_chassis in [false, true] {
                let want = shapes
                    .iter()
                    .filter(|r| r[2] == side as usize as f64 && (r[3] == 1.) == on_chassis);
                let found = found.iter().filter(|c| c.on_chassis == on_chassis);
                for (c, r) in found.zip(want) {
                    let [a, b] = c.ends;
                    assert!(
                        ((b - a).norm() - r[4]).abs() < LENGTH && (c.radius - r[5]).abs() < LENGTH
                    );
                    assert!((0.5 * (a + b) - v3(&r[6..])).norm() < LENGTH);
                    assert!(((b - a) / r[4] - v3(&r[9..])).norm() < 1e-13);
                    let color = [c.color.r, c.color.g, c.color.b].map(f64::from);
                    assert_eq!(color, r[12..]);
                    count += 1;
                }
            }
        }
        assert_eq!((count, shapes.len()), ([6, 2][id], [6, 2][id]));
        assert!(rig.shapes(1, Side::Left).is_none());

        for r in rows(5., id) {
            let loc = v3(&r[2..]);
            let posts = [[r[5], r[6]]];
            rig.compiled_quirks = true;
            let s = rig.terrain_sample(loc, &posts).unwrap();
            assert_eq!((s.height, s.point), (r[7], v3(&r[8..])));
            assert_eq!((s.normal, s.friction), (v3(&r[11..]), r[14]));
            // The documented point lies on the terrain: on the post.
            rig.compiled_quirks = false;
            let s = rig.terrain_sample(loc, &posts).unwrap();
            assert_eq!(s.point, Vec3::new(loc.x, loc.y, r[7]));
        }
        assert!(rig.terrain_sample(Vec3::ZERO, &[]).is_none());
        assert!(rig.terrain_sample(Vec3::X * f64::NAN, &[[0.; 2]]).is_none());
    }
}

/// Two axles with brakes, tires and joints, one steering mechanism and one subchassis.
fn car() -> VehicleRecord {
    let axle = r#"{"suspension":{"components":{"bodies":[{"assets":{
        "primitives":[{"kind":"sphere","radius":1}],
        "mesh":[{"kind":"sphere","radius":2},{"kind":"sphere","radius":3}]}}],"joints":[
        {"name":"revolute_L","violations":[1e-6]},{"name":"revolute_R","violations":[2e-6]}]}},
        "brakes":[{},{}],"wheels":[{"tire":{}},{"tire":{}}],"antiroll":{}}"#;
    let text = format!(
        r#"{{"axles":[{axle},{axle}],"steerings":[{{"components":{{"joints":[
        {{"name":"arm","violations":[3e-6]}}]}}}}],"subchassis":[{{}}]}}"#
    );
    VehicleRecord::from_value(&Value::parse(&text).unwrap()).unwrap()
}

#[test]
fn tested_parts_match_cpp() {
    let file = include_str!("../../data/vehicle/hmmwv/suspensionTest/HMMWV_ST_front.json");
    let spec = SuspensionRigSpec::from_json(file).unwrap();
    assert_eq!((&spec.axles[..], &spec.steerings[..]), (&[0][..], &[0][..]));
    let mut car = car();
    let untouched = car.clone();
    let vis = RigVisualization {
        suspension: VisualizationType::Mesh,
        ..RigVisualization::default()
    };
    spec.configure(&mut car, &vis).unwrap();
    for r in rows(6., 0).iter().chain(&rows(6., 1)) {
        let i = r[3] as usize;
        let part = match r[2] {
            0. => &car.chassis,
            1. => &car.axles[i].suspension,
            2. => &car.steerings[i],
            _ => &car.axles[i].brakes[0],
        };
        assert_eq!(part.output_enabled(), r[4] == 1., "{r:?}");
    }
    assert!(!car.subchassis[0].output_enabled());
    // The tested suspension shows its two meshes and the other one nothing.
    let shown = |a: usize| {
        car.axles[a].suspension.components.bodies[0]
            .shown
            .as_ref()
            .map_or(0, Vec::len)
    };
    assert_eq!([shown(0), shown(1)], [2, 0]);
    let groups = spec.constraint_violations(&car);
    let names: Vec<_> = groups.iter().map(|g| &*g.joints[0].0).collect();
    assert_eq!(names, ["revolute_L", "revolute_R", "arm"]);
    assert_eq!(groups[1].joints[0].1, [2e-6]);

    // IncludeSubchassis and IncludeSteeringMechanism.
    let mut more = spec.clone();
    more.include_subchassis(0);
    let mut other = untouched.clone();
    more.configure(&mut other, &vis).unwrap();
    assert!(other.subchassis[0].output_enabled());
    more.include_steering(1);
    let kept = other.clone();
    assert!(more.configure(&mut other, &vis).is_none());
    assert_eq!(other, kept);
    let mut bare = untouched.clone();
    bare.axles[0].wheels[1].tire = None;
    let kept = bare.clone();
    assert!(spec.configure(&mut bare, &vis).is_none());
    assert_eq!(bare, kept);
}
