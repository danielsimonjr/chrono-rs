//! Replays `fmi-units.csv` (src/tests/rust/fmi-units.sh): the compiled
//! FMU_PathFollowerDriver units of Chrono::Vehicle driven through their FMI 2.0
//! C interface, co-simulation and model exchange.
//!
//! Tolerance: 1e-11 absolute on commands (bounded by 1), errors and locations
//! (below 100 m). The frame quaternion and velocity are rebuilt from x, y, yaw
//! and speed with `cos` and `sin`, whose last bit may differ from the C library.
use chrono_rs::{
    fmi2::{
        driver::{PathFollowerCosim, PathFollowerModex, PATH_FILE},
        units::Component,
    },
    fmi3::{MachineState, Type, Value},
};

const TABLE: &str = include_str!("fmi-units.csv");
// Byte-identical to data/vehicle/fmi/path_follower/ISO_double_lane_change.txt, the FMU resource.
const PATH: &str = include_str!("../../data/vehicle/paths/ISO_double_lane_change.txt");
const TOL: f64 = 1e-11;

fn rows(kind: &str) -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .filter(|l| l.split(',').next() == Some(kind))
        .map(|l| l.split(',').skip(1).map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn resources() -> Vec<(String, String)> {
    vec![(PATH_FILE.to_owned(), PATH.to_owned())]
}

trait Access {
    fn put(&mut self, name: &str, v: f64) -> Option<()>;
    fn read(&self, name: &str) -> f64;
}

impl<M: chrono_rs::fmi2::units::Model> Access for Component<M> {
    fn put(&mut self, name: &str, v: f64) -> Option<()> {
        let (ty, r) = self.reference(name)?;
        self.set(ty, r, Value::Real(v))
    }
    fn read(&self, name: &str) -> f64 {
        let (ty, r) = self.reference(name).unwrap();
        match self.get(ty, r) {
            Some(Value::Real(x)) => x,
            other => panic!("{name}: {other:?}"),
        }
    }
}

fn frame(c: &mut impl Access, x: f64, y: f64, yaw: f64, speed: f64, target: f64) {
    let (s, co) = (yaw / 2.).sin_cos();
    for (n, v) in [
        ("ref_frame.pos.x", x),
        ("ref_frame.pos.y", y),
        ("ref_frame.pos.z", 0.3),
        ("ref_frame.rot.e0", co),
        ("ref_frame.rot.e1", 0.),
        ("ref_frame.rot.e2", 0.),
        ("ref_frame.rot.e3", s),
        ("ref_frame.pos_dt.x", speed * yaw.cos()),
        ("ref_frame.pos_dt.y", speed * yaw.sin()),
        ("ref_frame.pos_dt.z", 0.),
        ("target_speed", target),
    ] {
        c.put(n, v).unwrap();
    }
}

fn close(what: &str, actual: f64, expected: f64) -> f64 {
    let e = (actual - expected).abs();
    assert!(e <= TOL, "{what}: {actual} vs {expected}");
    e
}

fn cosim() -> Component<PathFollowerCosim> {
    let mut c = Component::new(PathFollowerCosim::new(resources()).unwrap()).unwrap();
    c.enter_initialization_mode().unwrap();
    for (n, v) in [
        ("step_size", 0.004),
        ("Ki_steering", 0.05),
        ("Kd_steering", 0.02),
        ("Kp_speed", 0.6),
        ("throttle_threshold", 0.3),
        ("look_ahead_dist", 4.5),
    ] {
        c.put(n, v).unwrap();
    }
    c.exit_initialization_mode().unwrap();
    c
}

#[test]
fn cosimulation_matches_the_compiled_fmu() {
    let table = rows("cs");
    assert_eq!(table.len(), 241);
    let mut c = cosim();
    let init = &table[0];
    let mut worst = 0f64;
    for (n, i) in [("init_loc.x", 3), ("init_loc.y", 4), ("init_yaw", 5)] {
        worst = worst.max(close(n, c.read(n), init[i]));
    }
    let (mut t, mut braking, mut both) = (0., 0, 0);
    for r in &table[1..] {
        let interval = r[2];
        frame(&mut c, r[3], r[4], r[5], r[6], r[7]);
        c.do_step(t, interval).unwrap();
        t += interval;
        close("time", c.time(), r[1]);
        for (n, i) in [("steering", 8), ("throttle", 9), ("braking", 10)] {
            worst = worst.max(close(n, c.read(n), r[i]));
        }
        braking += usize::from(r[10] > 0.);
        both += usize::from(r[9] > 0. && r[9] < 1. && r[10] == 0.);
    }
    assert!(
        braking > 10 && both > 10,
        "both pedal branches: {braking} {both}"
    );
    eprintln!("co-simulation: largest error {worst:e}");
}

#[test]
fn a_rising_first_segment_sets_the_initial_yaw() {
    let r = &rows("cs2")[0];
    let sample = include_str!("../../data/vehicle/paths/sample.txt");
    let mut c =
        Component::new(PathFollowerCosim::new(vec![("sample.txt".into(), sample.into())]).unwrap())
            .unwrap();
    c.enter_initialization_mode().unwrap();
    let (ty, path) = c.reference("path_file").unwrap();
    c.set(ty, path, Value::Text("sample.txt".into())).unwrap();
    c.exit_initialization_mode().unwrap();
    for (n, i) in [("init_loc.x", 3), ("init_loc.y", 4), ("init_yaw", 5)] {
        close(n, c.read(n), r[i]);
    }
    assert!(r[5] > 0.02, "the first segment rises");
    // CreateDriver turns the reference frame to the initial yaw.
    close(
        "ref_frame.rot.e3",
        c.read("ref_frame.rot.e3"),
        (r[5] / 2.).sin(),
    );
}

#[test]
fn model_exchange_matches_the_compiled_fmu() {
    let table = rows("me");
    assert_eq!(table.len(), 200);
    let mut m = PathFollowerModex::new(resources()).unwrap();
    m.compiled_quirks = true;
    let mut c = Component::new(m).unwrap();
    c.enter_initialization_mode().unwrap();
    for (n, v) in [
        ("Ki_steering", 0.05),
        ("Ki_speed", 0.1),
        ("throttle_threshold", 0.3),
        ("look_ahead_dist", 4.5),
    ] {
        c.put(n, v).unwrap();
    }
    c.exit_initialization_mode().unwrap();
    let mut q = [0.01, -0.02];
    let mut worst = 0f64;
    let names = [
        "steering",
        "throttle",
        "braking",
        "sentinel_loc.x",
        "sentinel_loc.y",
        "sentinel_loc.z",
        "target_loc.x",
        "target_loc.y",
        "target_loc.z",
        "err_lat",
        "err_long",
    ];
    for r in &table {
        let h = r[2];
        c.set_time(r[1]).unwrap();
        c.set_continuous_states(&q).unwrap();
        frame(&mut c, r[3], r[4], r[5], r[6], r[7]);
        let d = c.derivatives().unwrap();
        for (i, n) in names.iter().enumerate() {
            worst = worst.max(close(n, c.read(n), r[8 + i]));
        }
        worst = worst.max(close("der0", d[0], r[19]));
        worst = worst.max(close("der1", d[1], r[20]));
        q = [q[0] + h * d[0], q[1] + h * d[1]];
    }
    eprintln!("model exchange: largest error {worst:e}");
}

#[test]
fn model_exchange_derivatives_are_the_errors_by_default() {
    let mut c = Component::new(PathFollowerModex::new(resources()).unwrap()).unwrap();
    c.enter_initialization_mode().unwrap();
    c.exit_initialization_mode().unwrap();
    c.set_continuous_states(&[0.3, -0.4]).unwrap();
    frame(&mut c, 20., 0.7, 0.1, 8., 10.);
    let d = c.derivatives().unwrap();
    let (s, t) = (
        [c.read("sentinel_loc.x"), c.read("sentinel_loc.y")],
        [c.read("target_loc.x"), c.read("target_loc.y")],
    );
    let distance = ((t[0] - s[0]).powi(2) + (t[1] - s[1]).powi(2)).sqrt();
    // The vehicle is left of the path centre (y > 0.2 at x = 24.5): the target is to the right.
    assert!((d[0] + distance).abs() < 1e-12, "{d:?} {distance}");
    assert!((d[1] - (10. - 8.)).abs() < 1e-12);
    assert_eq!(c.read("err_long"), -0.4, "err_long is the second state");
    // Steering is Kp e + Ki q with the default gains (0.8, 0).
    assert!((c.read("steering") - (-0.8 * distance).max(-1.)).abs() < 1e-12);
}

#[test]
fn refused_calls_keep_the_component() {
    let mut c = Component::new(PathFollowerCosim::new(resources()).unwrap()).unwrap();
    assert!(
        c.do_step(0., 0.1).is_none(),
        "no step before initialization"
    );
    assert!(
        c.put("target_speed", 3.).is_none(),
        "an input is not settable when instantiated"
    );
    c.enter_initialization_mode().unwrap();
    assert!(c.put("step_size", 0.).is_none());
    assert!(c.put("step_size", f64::NAN).is_none());
    let (ty, r) = c.reference("path_file").unwrap();
    assert!(
        c.set(Type::Float64, r, Value::Real(1.)).is_none(),
        "wrong type"
    );
    c.set(ty, r, Value::Text("resources/missing.txt".into()))
        .unwrap();
    assert!(c.exit_initialization_mode().is_none());
    assert_eq!(c.state(), MachineState::InitializationMode);
    c.set(ty, r, Value::Text(format!("resources/{PATH_FILE}")))
        .unwrap();
    c.exit_initialization_mode().unwrap();
    assert!(
        c.put("Kp_steering", 2.).is_none(),
        "a fixed parameter is not settable after initialization"
    );
    assert_eq!(c.read("Kp_steering"), 0.8);
    let time = c.time();
    assert!(c.do_step(0., 1000.).is_none(), "1e5 internal steps at most");
    c.put("target_speed", 3.).unwrap();
    assert!(c.do_step(0., 0.).is_none() && c.do_step(0., -1.).is_none());
    assert_eq!(c.time(), time);
    c.do_step(0., 0.01).unwrap();
    assert!((c.time() - 0.01).abs() < 1e-15);
    c.terminate().unwrap();
    assert!(c.do_step(0.01, 0.01).is_none());
    let mut m = Component::new(PathFollowerModex::new(resources()).unwrap()).unwrap();
    assert!(
        m.derivatives().is_none(),
        "no derivatives before initialization"
    );
    assert!(
        m.set_continuous_states(&[1.]).is_none()
            && m.set_continuous_states(&[1., f64::NAN]).is_none()
    );
    assert_eq!(m.continuous_states(), vec![0., 0.]);
    assert!(PathFollowerCosim::new(vec![("x".into(), " ".repeat((1 << 20) + 1))]).is_none());
}
