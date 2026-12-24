//! Data collection of the steering and speed controllers, the path line of the
//! drivers, the controllers of the ACC driver and the terrain functors against
//! the compiled classes (src/tests/rust/driver-outputs.sh).
use chrono_rs::{
    controller::{
        PathSteering, PathSteeringPp, PathSteeringSr, PathSteeringStanley, PathSteeringXt,
        RecordedSteering, SteeringController,
    },
    curve::BezierCurve,
    driver::{AccDriver, AdaptiveSpeedController, ClosedLoopDriver, DataLog, DriverPathLine},
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    terrain::Terrain,
    vehicle_core::TerrainFunctors,
};

// Declared before the comparison. The logs have six decimals after the leading digit.
const LOG: f64 = 1e-6;
const INPUT: f64 = 1e-11;
const POINT: f64 = 1e-12;

fn path() -> BezierCurve {
    BezierCurve::parse(include_str!("driver-path.txt"), false).unwrap()
}

fn rows(kind: f64) -> Vec<Vec<f64>> {
    include_str!("driver-outputs.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == kind)
        .collect()
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn frame(r: &[f64]) -> MovingFrame {
    let rotation = Quat::new(r[3], r[4], r[5], r[6]);
    MovingFrame {
        velocity: v3(&r[7..]),
        ..MovingFrame::from(Frame::new(v3(r), rotation))
    }
}

/// Compare the log with the lines of the file; the columns in `skip` are not compared.
fn same_log(log: &DataLog, id: f64, skip: std::ops::Range<usize>) -> f64 {
    let want: Vec<_> = rows(1.).into_iter().filter(|r| r[1] == id).collect();
    let text = log.text().unwrap();
    assert_eq!((text.lines().count(), want.len()), (18, 18));
    let mut worst = 0_f64;
    for (line, r) in text.lines().zip(&want) {
        assert!(line.ends_with('\t') && line.starts_with(['+', '-']));
        let values: Vec<f64> = line
            .split_terminator('\t')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(values.len(), r.len() - 3);
        for (k, (a, b)) in values.iter().zip(&r[3..]).enumerate() {
            if !skip.contains(&k) {
                worst = worst.max((a - b).abs() / b.abs().max(1.));
            }
        }
    }
    assert!(worst <= LOG, "controller {id}: {worst:e}");
    worst
}

fn collect(id: f64, mut step: impl FnMut(usize, &[f64])) {
    let inputs: Vec<_> = rows(0.).into_iter().filter(|r| r[1] == id).collect();
    assert_eq!(inputs.len(), 30);
    for (i, r) in inputs.iter().enumerate() {
        step(i, r);
    }
}

fn switch(log: &mut DataLog, step: usize, enabled: f64) {
    match step {
        3 | 5 | 20 => log.start(),
        11 => log.stop(),
        _ => {}
    }
    assert_eq!(log.is_enabled(), enabled == 1.);
    assert_eq!(log.is_available(), step >= 3);
}

#[test]
fn data_collection_matches_cpp() {
    let p = path;
    let mut stanley = PathSteeringStanley::new(p(), 0.5).unwrap();
    let mut xt = PathSteeringXt::new(p(), 0.5).unwrap();
    let mut pp = PathSteeringPp::new(p(), 0.5, 2.5).unwrap();
    assert!(stanley.set_look_ahead_distance(5.) && xt.set_look_ahead_distance(5.));
    assert!(pp.set_preview_distance(5.));
    let controllers: [SteeringController; 5] = [
        PathSteering::new(p(), 5., [0.; 3], false).unwrap().into(),
        xt.into(),
        PathSteeringSr::new(p(), false, 0.5, 2.5).unwrap().into(),
        stanley.into(),
        pp.into(),
    ];
    for (k, controller) in controllers.into_iter().enumerate() {
        let id = (k + 1) as f64;
        let mut c = RecordedSteering::new(controller);
        assert_eq!(c.controller.path().knots(), path().knots());
        collect(id, |i, r| {
            let f = frame(&r[5..]);
            if i == 0 {
                c.controller.reset(f.frame).unwrap();
            }
            switch(&mut c.log, i, r[3]);
            c.advance(f, r[4], 0.05).unwrap();
        });
        // The compiled pure-pursuit controller never sets its target (columns 1 to 3).
        let skip = if k == 4 { 1..4 } else { 0..0 };
        eprintln!("controller {id}: log {:e}", same_log(&c.log, id, skip));
        let before = c.log.clone();
        assert!(c.advance(MovingFrame::default(), f64::NAN, 0.05).is_none());
        assert!(c.advance(MovingFrame::default(), 0., 0.).is_none());
        assert_eq!(c.log, before);
    }
    let mut c = AdaptiveSpeedController::new([0.; 3]).unwrap();
    collect(6., |i, r| {
        let f = frame(&r[5..]);
        if i == 0 {
            c.reset(&f).unwrap();
        }
        switch(&mut c.log, i, r[3]);
        c.advance(&f, 12., 2., 3., 30., r[4], 0.05).unwrap();
    });
    same_log(&c.log, 6., 0..0);
    let before = c.log.clone();
    let rest = MovingFrame::default();
    assert!(c.advance(&rest, 12., 2., 3., 30., f64::NAN, 0.05).is_none());
    assert!(c.advance(&rest, 12., 0., 3., 30., 0., 0.05).is_none());
    assert_eq!(c.log, before);
}

#[test]
fn data_log_is_bounded() {
    let mut log = DataLog::default();
    log.record(&[1.]);
    assert_eq!(log.text(), None);
    log.start();
    assert_eq!(log.text(), Some(""));
    for _ in 0..DataLog::MAX_ROWS + 3 {
        log.record(&[-1., 2.]);
    }
    let text = log.text().unwrap();
    assert_eq!(text.lines().count(), DataLog::MAX_ROWS);
    assert!(text.starts_with("-1.000000e+00\t+2.000000e+00\t\n"));
}

#[test]
fn driver_path_line_matches_cpp() {
    let line = DriverPathLine::new(path(), "test_path").unwrap();
    let points = line.points().unwrap();
    for r in rows(2.) {
        assert_eq!(line.render_points() as f64, r[2]);
        if r[1] > 0. {
            let c = line.color;
            assert_eq!([c.r, c.g, c.b].map(f64::from), r[3..6]);
        }
    }
    assert_eq!(points.len(), 400);
    let samples = rows(3.);
    assert_eq!(samples.len(), 66);
    for r in samples {
        assert!((points[r[2] as usize] - v3(&r[3..])).norm() < POINT);
    }
    // WriteCurvePovray writes X in the place of Y for the first point alone.
    let compiled = include_str!("driver-path.inc");
    let first = ("<-20, 0.1, -20>", "<-20, 0.1, 0>");
    assert_eq!(compiled.matches(first.0).count(), 1);
    assert_eq!(line.povray().unwrap(), compiled.replace(first.0, first.1));
    // SetColor changes the line and not the exported file.
    let mut blue = line.clone();
    blue.color = chrono_rs::color::Color::new(0., 0., 1.);
    assert_eq!((blue.povray(), blue.name()), (line.povray(), "test_path"));
    for name in ["", "3d", "a b"] {
        assert!(DriverPathLine::new(path(), name).is_none());
    }
    let long: Vec<_> = (0..250).map(|i| Vec3::X * f64::from(i)).collect();
    let long = DriverPathLine::new(BezierCurve::new(long, false).unwrap(), "p").unwrap();
    assert_eq!(long.points().unwrap().len(), 500);
}

#[test]
fn acc_driver_controllers_match_cpp() {
    let steering = PathSteering::new(path(), 5., [0.; 3], false).unwrap();
    let speed = AdaptiveSpeedController::new([0.; 3]).unwrap();
    let mut d = AccDriver::new(steering, speed, 12., 2., 7., 40.).unwrap();
    let s = d.steering_controller_mut();
    assert!(s.set_gains(0.5, 0.1, 0.02) && s.set_look_ahead_distance(6.));
    assert!(!s.set_gains(f64::NAN, 0., 0.) && !s.set_look_ahead_distance(f64::INFINITY));
    assert!(d.speed_controller_mut().set_gains(0.3, 0.05, 0.01));
    assert!(d.set_throttle_threshold(0.1) && !d.set_throttle_threshold(f64::NAN));
    d.speed_controller_mut().log.start();
    assert_eq!(d.steering_controller().path().knots(), path().knots());
    let rows = rows(4.);
    d.reset(frame(&rows[0][3..])).unwrap();
    let mut worst = 0_f64;
    for r in &rows {
        assert!(d.set_distance(40. - 8. * r[1]));
        let out = d.advance(frame(&r[3..]), r[2], 0.05).unwrap().inputs;
        for (a, b) in [out.steering, out.throttle, out.brake].iter().zip(&r[13..]) {
            worst = worst.max((a - b).abs());
        }
    }
    eprintln!("ACC inputs: {worst:e}");
    assert!(worst < INPUT);
    assert!(d.advance(frame(&rows[0][3..]), f64::NAN, 0.05).is_none());
    assert_eq!(d.speed_controller().log.text().unwrap().lines().count(), 6);
}

#[test]
fn closed_loop_throttle_threshold_matches_cpp() {
    let steering = PathSteering::new(path(), 5., [0.; 3], false).unwrap();
    let mut d = ClosedLoopDriver::new(steering, 12., [0.4, 0., 0.], 0., 0.).unwrap();
    assert!(d.set_throttle_threshold(0.4) && !d.set_throttle_threshold(f64::NAN));
    let at = frame(&rows(4.)[0][3..]);
    d.reset(at.frame).unwrap();
    let mut braked = 0;
    for r in rows(5.) {
        assert!(d.set_target_speed(r[2]));
        let out = d.advance(at, 0., 0.05).unwrap().inputs;
        assert!((out.throttle - r[3]).abs() < INPUT && (out.brake - r[4]).abs() < INPUT);
        braked += usize::from(out.brake > 0.);
    }
    assert!((1..10).contains(&braked));
}

#[test]
fn vehicle_constants_match_cpp() {
    use chrono_rs::{
        driveline::track::flag,
        vehicle_core::{collision_family as family, output_information as out, part_tag as tag},
        wheel::Side,
    };
    let rows = rows(6.);
    assert_eq!(rows.len(), 6);
    assert_eq!([Side::Left as usize, Side::Right as usize], [0, 1]);
    assert_eq!(rows[0][2..], [0., 1.]);
    let tags = [
        tag::CHASSIS,
        tag::CHASSIS_REAR,
        tag::SUBCHASSIS,
        tag::SUSPENSION,
        tag::STEERING,
        tag::ANTIROLLBAR,
        tag::WHEEL,
        tag::TIRE,
        tag::SPROCKET,
        tag::IDLER,
        tag::TRACK_WHEEL,
        tag::SHOE,
        tag::TRACK_SUSPENSION,
    ];
    assert_eq!(tags.map(f64::from), rows[2][2..]);
    let flags = [
        flag::NONE,
        flag::CHASSIS,
        flag::SPROCKET_LEFT,
        flag::SPROCKET_RIGHT,
        flag::IDLER_LEFT,
        flag::IDLER_RIGHT,
        flag::WHEELS_LEFT,
        flag::WHEELS_RIGHT,
        flag::SHOES_LEFT,
        flag::SHOES_RIGHT,
        flag::ROLLERS_LEFT,
        flag::ROLLERS_RIGHT,
        flag::ALL,
    ];
    assert_eq!(flags.map(f64::from), rows[3][2..]);
    let families = [
        family::CHASSIS,
        family::TIRE,
        family::WHEEL,
        family::IDLER,
        family::TRACK_WHEEL,
        family::ROLLER,
        family::SHOE,
    ];
    assert_eq!(families.map(f64::from), rows[4][2..]);
    let outputs = [out::SPRINGS, out::SHOCKS, out::CONSTRAINTS, out::TESTRIG];
    assert_eq!(outputs.map(f64::from), rows[5][2..]);
}

#[test]
fn terrain_functors_match_cpp() {
    let mut terrain = Terrain::flat(0., f64::from(0.8_f32)).unwrap();
    let tilt = Quat::from_axis_angle(Vec3::Y, 0.1);
    let patch = Frame::new(Vec3::Z * 0.3, tilt);
    terrain
        .add_patch(patch, 20., 20., f64::from(0.7_f32))
        .unwrap();
    let mut count = 0;
    for l in include_str!("terrain-functors.csv").lines() {
        let r: Vec<f64> = l.split(',').map(|v| v.parse().unwrap()).collect();
        let mask = r[0] as u32;
        let mut f = TerrainFunctors::default();
        if mask & 1 != 0 {
            f.height = Some(Box::new(|p| 0.1 * p.x + 0.2 * p.y));
        }
        if mask & 2 != 0 {
            f.point = Some(Box::new(|p| Vec3::new(p.x + 1., p.y - 1., 0.5 * p.z)));
        }
        if mask & 4 != 0 {
            f.normal = Some(Box::new(|_| Vec3::new(0.6, 0., 0.8)));
        }
        if mask & 8 != 0 {
            f.friction = Some(Box::new(|p| 0.25 + 0.125 * p.x.abs()));
        }
        let loc = v3(&r[1..]);
        let s = f.apply(loc, terrain.query(loc).unwrap()).unwrap();
        let (p, n) = (s.point, s.normal);
        let found = [s.height, p.x, p.y, p.z, n.x, n.y, n.z, s.friction];
        for (a, b) in found.iter().zip(&r[4..]) {
            // The Bullet ray of the box patch has a tolerance of its own (terrain_rigid.rs).
            assert!((a - b).abs() < 1e-7, "mask {mask}: {found:?} {:?}", &r[4..]);
        }
        count += 1;
    }
    assert_eq!(count, 48);
    let base = terrain.query(Vec3::ZERO).unwrap();
    let nan = TerrainFunctors {
        height: Some(Box::new(|_| f64::NAN)),
        ..TerrainFunctors::default()
    };
    assert!(nan.apply(Vec3::ZERO, base).is_none());
}
