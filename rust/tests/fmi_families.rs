//! The family accessors of FmuChronoUnit (fmi2 and fmi3 ChFmuForgeImport.h) on the
//! FMU_PathFollowerDriver unit: the co-simulation rows of fmi-units.csv (the compiled
//! unit) replayed with SetFrameMovingVariable for the reference frame and
//! GetVecVariable for the initial location, and the round trip of every family.
//!
//! Tolerance: 1e-11 absolute, as fmi_units.rs (the frame is rebuilt from x, y, yaw and
//! speed with `sin` and `cos`).
use chrono_rs::{
    fmi2::{
        driver::{PathFollowerCosim, PATH_FILE},
        units::Component,
    },
    fmi3::{FamilyKind, Type, Value},
    math::{Frame, Quat, Vec3},
};

const TABLE: &str = include_str!("fmi-units.csv");
const PATH: &str = include_str!("../../data/vehicle/paths/ISO_double_lane_change.txt");
const TOL: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .filter(|l| l.split(',').next() == Some("cs"))
        .map(|l| l.split(',').skip(1).map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn read(c: &Component<PathFollowerCosim>, name: &str) -> f64 {
    let (ty, r) = c.reference(name).unwrap();
    match c.get(ty, r) {
        Some(Value::Real(x)) => x,
        other => panic!("{name}: {other:?}"),
    }
}

fn put(c: &mut Component<PathFollowerCosim>, name: &str, v: f64) {
    let (ty, r) = c.reference(name).unwrap();
    c.set(ty, r, Value::Real(v)).unwrap();
}

fn unit() -> Component<PathFollowerCosim> {
    let model = PathFollowerCosim::new(vec![(PATH_FILE.to_owned(), PATH.to_owned())]).unwrap();
    let mut c = Component::new(model).unwrap();
    c.enter_initialization_mode().unwrap();
    for (n, v) in [
        ("step_size", 0.004),
        ("Ki_steering", 0.05),
        ("Kd_steering", 0.02),
        ("Kp_speed", 0.6),
        ("throttle_threshold", 0.3),
        ("look_ahead_dist", 4.5),
    ] {
        put(&mut c, n, v);
    }
    c.exit_initialization_mode().unwrap();
    c
}

#[test]
fn frame_moving_and_vec_accessors_replay_the_compiled_unit() {
    let table = rows();
    let mut c = unit();
    let init = c.get_vec("init_loc").unwrap();
    assert!((init.x - table[0][3]).abs() <= TOL && (init.y - table[0][4]).abs() <= TOL);
    let mut t = 0.;
    let mut worst = 0f64;
    for r in &table[1..] {
        let (x, y, yaw, speed) = (r[3], r[4], r[5], r[6]);
        let (s, co) = (yaw / 2.).sin_cos();
        let frame = Frame::new(Vec3::new(x, y, 0.3), Quat::new(co, 0., 0., s));
        let pos_dt = Vec3::new(speed * yaw.cos(), speed * yaw.sin(), 0.);
        c.set_frame_moving("ref_frame", frame, pos_dt, Quat::new(0., 0., 0., 0.))
            .unwrap();
        put(&mut c, "target_speed", r[7]);
        c.do_step(t, r[2]).unwrap();
        t += r[2];
        for (n, i) in [("steering", 8), ("throttle", 9), ("braking", 10)] {
            let e = (read(&c, n) - r[i]).abs();
            assert!(e <= TOL, "{n}: {} vs {}", read(&c, n), r[i]);
            worst = worst.max(e);
        }
    }
    eprintln!(
        "families: {} rows, largest error {worst:e}",
        table.len() - 1
    );
}

#[test]
fn every_family_round_trips_and_rejections_keep_the_unit() {
    let mut c = unit();
    let frame = Frame::new(Vec3::new(1., -2., 3.5), Quat::new(0.5, 0.5, -0.5, 0.5));
    let (pos_dt, rot_dt) = (Vec3::new(-0.25, 4., 0.), Quat::new(0.1, -0.2, 0.3, -0.4));
    c.set_frame_moving("ref_frame", frame, pos_dt, rot_dt)
        .unwrap();
    assert_eq!(
        c.get_frame_moving("ref_frame").unwrap(),
        (frame, pos_dt, rot_dt)
    );
    assert_eq!(c.get_coordsys("ref_frame").unwrap(), frame);
    assert_eq!(c.get_vec("ref_frame.pos_dt").unwrap(), pos_dt);
    assert_eq!(c.get_quat("ref_frame.rot_dt").unwrap(), rot_dt);
    // Component names: ref_frame.pos.y is the second value of the coordsys.
    assert_eq!(read(&c, "ref_frame.pos.y"), -2.);
    assert_eq!(read(&c, "ref_frame.rot_dt.e3"), -0.4);
    let moved = Frame::new(Vec3::new(7., 8., 9.), Quat::new(1., 0., 0., 0.));
    c.set_coordsys("ref_frame", moved).unwrap();
    assert_eq!(c.get_coordsys("ref_frame").unwrap(), moved);
    assert_eq!(c.get_vec("ref_frame.pos_dt").unwrap(), pos_dt);
    c.set_vec("ref_frame.pos", Vec3::new(-1., -1., -1.))
        .unwrap();
    c.set_quat("ref_frame.rot", Quat::new(0., 1., 0., 0.))
        .unwrap();
    assert_eq!(
        c.get_family(FamilyKind::Coordsys, "ref_frame").unwrap(),
        [-1., -1., -1., 0., 1., 0., 0.]
    );
    // Missing members, wrong counts and refused variables keep the unit unchanged.
    let before = c.get_family(FamilyKind::FrameMoving, "ref_frame").unwrap();
    assert_eq!(c.get_vec("nothing"), None);
    assert_eq!(c.set_vec("nothing", Vec3::default()), None);
    assert_eq!(
        c.set_family(FamilyKind::Vector, "ref_frame.pos", &[1., 2.]),
        None
    );
    // init_loc is an output: SetVariable refuses it after the components before it.
    assert_eq!(c.set_vec("init_loc", Vec3::new(5., 5., 5.)), None);
    // A refused third value restores the first two.
    assert_eq!(
        c.set_vec("ref_frame.pos", Vec3::new(4., 4., f64::NAN)),
        None
    );
    assert_eq!(
        c.get_family(FamilyKind::FrameMoving, "ref_frame").unwrap(),
        before
    );
    let init = c.get_vec("init_loc").unwrap();
    assert_ne!(init, Vec3::new(5., 5., 5.));
    let (ty, r) = c.reference("init_loc.x").unwrap();
    assert_eq!(ty, Type::Float64);
    assert!(c.set(ty, r, Value::Real(5.)).is_none());
}
