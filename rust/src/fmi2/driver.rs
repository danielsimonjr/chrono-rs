//! `FMU_PathFollowerDriver` of `src/chrono_vehicle/fmi`: the co-simulation unit
//! (ChPathSteeringControllerPID and ChSpeedControllerPID on a Bezier path) and the
//! model-exchange unit (proportional-integral steering and speed laws whose
//! integral errors are the continuous states). Lengths in m, speeds in m/s,
//! commands dimensionless.
use super::units::{fixed_steps, Model};
use crate::{
    controller::PathSteering,
    curve::BezierCurve,
    driver::SpeedController,
    fmi3::{Causality as C, Exporter, Family, Initial, Value, Variability as V, Version},
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
};

/// Resource prefix of a start value: the C++ writes the absolute resource folder.
pub const RESOURCES: &str = "resources/";
/// The path file of the two units.
pub const PATH_FILE: &str = "ISO_double_lane_change.txt";
/// Largest path text a unit accepts.
pub const MAX_PATH_TEXT: usize = 1 << 20;

/// `ChFrameMoving` as the 14 Real values of the `ref_frame` family.
fn frame_family(v: &[f64; 14]) -> Family {
    Family::FrameMoving(
        [v[0], v[1], v[2]],
        [v[3], v[4], v[5], v[6]],
        [v[7], v[8], v[9]],
        [v[10], v[11], v[12], v[13]],
    )
}

fn identity_frame() -> [f64; 14] {
    let mut f = [0.; 14];
    f[3] = 1.;
    f
}

fn pose(f: &[f64; 14]) -> Frame {
    Frame::new(
        Vec3::new(f[0], f[1], f[2]),
        Quat::new(f[3], f[4], f[5], f[6]),
    )
}

fn moving(f: &[f64; 14]) -> MovingFrame {
    let mut m = MovingFrame::from(pose(f));
    m.velocity = Vec3::new(f[7], f[8], f[9]);
    m
}

/// Index of a family component, `prefix.pos.x` .. `prefix.rot_dt.e3`.
fn component(name: &str, prefix: &str, kind: crate::fmi3::FamilyKind) -> Option<usize> {
    let rest = name.strip_prefix(prefix)?.strip_prefix('.')?;
    kind.components("")
        .iter()
        .position(|c| c.trim_start_matches('.') == rest)
}

fn real(value: Value) -> Option<f64> {
    match value {
        Value::Real(x) if x.is_finite() => Some(x),
        _ => None,
    }
}

/// The two path controllers built at initialization.
#[derive(Clone, Debug)]
struct Controllers {
    steering: PathSteering,
    speed: SpeedController,
}

/// Co-simulation `FMU_PathFollowerDriver`.
#[derive(Clone, Debug)]
pub struct PathFollowerCosim {
    resources: Vec<(String, String)>,
    pub path_file: String,
    pub look_ahead_dist: f64,
    pub gains_steering: [f64; 3],
    pub throttle_threshold: f64,
    pub gains_speed: [f64; 3],
    pub step_size: f64,
    pub out_path: String,
    pub fps: f64,
    pub init_loc: [f64; 3],
    pub init_yaw: f64,
    pub ref_frame: [f64; 14],
    pub target_speed: f64,
    pub save_img: bool,
    pub steering: f64,
    pub throttle: f64,
    pub braking: f64,
    controllers: Option<Controllers>,
}

impl PathFollowerCosim {
    /// The constructor defaults. `resources` maps file names under
    /// [RESOURCES] to their text; at most 8 files of [MAX_PATH_TEXT] bytes.
    pub fn new(resources: Vec<(String, String)>) -> Option<Self> {
        if resources.len() > 8
            || resources
                .iter()
                .any(|(n, t)| n.len() > 256 || t.len() > MAX_PATH_TEXT)
        {
            return None;
        }
        Some(Self {
            resources,
            path_file: format!("{RESOURCES}{PATH_FILE}"),
            look_ahead_dist: 5.,
            gains_steering: [0.8, 0., 0.],
            throttle_threshold: 0.2,
            gains_speed: [0.4, 0., 0.],
            step_size: 1e-3,
            out_path: ".".into(),
            fps: 60.,
            init_loc: [0.; 3],
            init_yaw: 0.,
            ref_frame: identity_frame(),
            target_speed: 0.,
            save_img: false,
            steering: 0.,
            throttle: 0.,
            braking: 0.,
            controllers: None,
        })
    }
}

/// Read the path named by a `path_file` value from the resources.
fn load_path(resources: &[(String, String)], file: &str) -> Option<BezierCurve> {
    let name = file.strip_prefix(RESOURCES).unwrap_or(file);
    let (_, text) = resources.iter().find(|(n, _)| n == name)?;
    BezierCurve::parse(text, false)
}

/// `init_loc` and `init_yaw` of `CreateDriver`, and the frame they set.
fn first_segment(path: &BezierCurve) -> Option<([f64; 3], f64, [f64; 14])> {
    let (p0, p1) = (path.point(0)?, path.point(1)?);
    let yaw = (p1.y - p0.y).atan2(p1.x - p0.x);
    let (s, c) = (yaw / 2.).sin_cos();
    let mut frame = [0.; 14];
    frame[..7].copy_from_slice(&[p0.x, p0.y, p0.z, c, 0., 0., s]);
    Some(([p0.x, p0.y, p0.z], yaw, frame))
}

/// The throttle and brake split of both units for a clamped speed output.
fn pedals(out: f64, throttle: f64, threshold: f64) -> (f64, f64) {
    if out > 0. {
        (out, 0.)
    } else if throttle > threshold {
        (1. + out, 0.)
    } else {
        (0., -out)
    }
}

const FRAME: crate::fmi3::FamilyKind = crate::fmi3::FamilyKind::FrameMoving;

impl Model for PathFollowerCosim {
    fn table(&self) -> Result<Exporter, String> {
        let mut e = Exporter::new(Version::Fmi2, "FMU2cs_PathFollowerDriver", "", true, false);
        let fixed = |e: &mut Exporter, name: &str, value: Value, unit: &str, text: &str| {
            e.add(name, value, unit, text, C::Parameter, V::Fixed, None)
                .map(|_| ())
        };
        fixed(
            &mut e,
            "path_file",
            Value::Text(self.path_file.clone()),
            "1",
            "path specification file",
        )?;
        let reals = [
            (
                "look_ahead_dist",
                self.look_ahead_dist,
                "1",
                "look-ahead distance, steering controller",
            ),
            (
                "Kp_steering",
                self.gains_steering[0],
                "1",
                "proportional gain, steering controller",
            ),
            (
                "Ki_steering",
                self.gains_steering[1],
                "1",
                "integral gain, steering controller",
            ),
            (
                "Kd_steering",
                self.gains_steering[2],
                "1",
                "derivative gain, steering controller",
            ),
            (
                "throttle_threshold",
                self.throttle_threshold,
                "1",
                "threshold for throttle/brake control, speed controller",
            ),
            (
                "Kp_speed",
                self.gains_speed[0],
                "1",
                "proportional gain, speed controller",
            ),
            (
                "Ki_speed",
                self.gains_speed[1],
                "1",
                "integral gain, speed controller",
            ),
            (
                "Kd_speed",
                self.gains_speed[2],
                "1",
                "derivative gain, speed controller",
            ),
            ("step_size", self.step_size, "s", "integration step size"),
        ];
        for (n, v, u, t) in reals {
            fixed(&mut e, n, Value::Real(v), u, t)?;
        }
        fixed(
            &mut e,
            "out_path",
            Value::Text(self.out_path.clone()),
            "1",
            "output directory",
        )?;
        fixed(
            &mut e,
            "fps",
            Value::Real(self.fps),
            "1",
            "rendering frequency",
        )?;
        e.add_family(
            &Family::Vector(self.init_loc),
            "init_loc",
            "m",
            "",
            "location of first path point",
            C::Output,
            V::Constant,
            None,
        )?;
        e.add(
            "init_yaw",
            Value::Real(self.init_yaw),
            "rad",
            "orientation of first path segment",
            C::Output,
            V::Constant,
            None,
        )?;
        e.add_family(
            &frame_family(&self.ref_frame),
            "ref_frame",
            "m",
            "m/s",
            "reference frame",
            C::Input,
            V::Continuous,
            None,
        )?;
        e.add(
            "target_speed",
            Value::Real(self.target_speed),
            "m/s",
            "target speed",
            C::Input,
            V::Continuous,
            None,
        )?;
        e.add(
            "save_img",
            Value::Boolean(self.save_img),
            "1",
            "trigger saving images",
            C::Input,
            V::Discrete,
            None,
        )?;
        for (n, v, t) in [
            ("steering", self.steering, "steering command"),
            ("throttle", self.throttle, "throttle command"),
            ("braking", self.braking, "braking command"),
        ] {
            e.add(
                n,
                Value::Real(v),
                "1",
                t,
                C::Output,
                V::Continuous,
                Some(Initial::Exact),
            )?;
        }
        Ok(e)
    }

    fn get(&self, name: &str) -> Option<Value> {
        let r = |x: f64| Some(Value::Real(x));
        match name {
            "path_file" => Some(Value::Text(self.path_file.clone())),
            "out_path" => Some(Value::Text(self.out_path.clone())),
            "save_img" => Some(Value::Boolean(self.save_img)),
            "look_ahead_dist" => r(self.look_ahead_dist),
            "Kp_steering" => r(self.gains_steering[0]),
            "Ki_steering" => r(self.gains_steering[1]),
            "Kd_steering" => r(self.gains_steering[2]),
            "throttle_threshold" => r(self.throttle_threshold),
            "Kp_speed" => r(self.gains_speed[0]),
            "Ki_speed" => r(self.gains_speed[1]),
            "Kd_speed" => r(self.gains_speed[2]),
            "step_size" => r(self.step_size),
            "fps" => r(self.fps),
            "init_yaw" => r(self.init_yaw),
            "target_speed" => r(self.target_speed),
            "steering" => r(self.steering),
            "throttle" => r(self.throttle),
            "braking" => r(self.braking),
            _ => {
                if let Some(i) = name
                    .strip_prefix("init_loc.")
                    .and_then(|c| ["x", "y", "z"].iter().position(|k| *k == c))
                {
                    return r(self.init_loc[i]);
                }
                component(name, "ref_frame", FRAME).and_then(|i| r(self.ref_frame[i]))
            }
        }
    }

    fn set(&mut self, name: &str, value: Value) -> Option<()> {
        match (name, value) {
            ("path_file", Value::Text(t)) if t.len() <= 4096 => self.path_file = t,
            ("out_path", Value::Text(t)) if t.len() <= 4096 => self.out_path = t,
            ("save_img", Value::Boolean(b)) => self.save_img = b,
            (name, value) => {
                let x = real(value)?;
                let slot = match name {
                    "look_ahead_dist" => &mut self.look_ahead_dist,
                    "Kp_steering" => &mut self.gains_steering[0],
                    "Ki_steering" => &mut self.gains_steering[1],
                    "Kd_steering" => &mut self.gains_steering[2],
                    "throttle_threshold" => &mut self.throttle_threshold,
                    "Kp_speed" => &mut self.gains_speed[0],
                    "Ki_speed" => &mut self.gains_speed[1],
                    "Kd_speed" => &mut self.gains_speed[2],
                    "step_size" if x > 0. => &mut self.step_size,
                    "fps" => &mut self.fps,
                    "target_speed" => &mut self.target_speed,
                    _ => &mut self.ref_frame[component(name, "ref_frame", FRAME)?],
                };
                *slot = x;
            }
        }
        Some(())
    }

    fn initialize(&mut self) -> Option<()> {
        let path = load_path(&self.resources, &self.path_file)?;
        let (loc, yaw, frame) = first_segment(&path)?;
        let steering = PathSteering::new(path, self.look_ahead_dist, self.gains_steering, false)?;
        let speed = SpeedController::new(self.gains_speed)?;
        self.init_loc = loc;
        self.init_yaw = yaw;
        // CreateDriver places the reference frame at the path start; speeds stay.
        self.ref_frame[..7].copy_from_slice(&frame[..7]);
        self.controllers = Some(Controllers { steering, speed });
        Some(())
    }

    fn synchronize(&mut self, _time: f64) {}

    fn outputs(&mut self) {}

    fn advance(&mut self, time: &mut f64, current: f64, interval: f64) -> Option<()> {
        let mut c = self.controllers.clone()?;
        let (frame, target, threshold) = (
            moving(&self.ref_frame),
            self.target_speed,
            self.throttle_threshold,
        );
        let mut out = (self.steering, self.throttle, self.braking);
        fixed_steps(time, current, interval, self.step_size, |t, h| {
            let speed = c.speed.advance(&frame, target, t, h)?.clamp(-1., 1.);
            let (throttle, braking) = pedals(speed, out.1, threshold);
            let steering = c.steering.advance(frame.frame, h)?.steering;
            out = (steering, throttle, braking);
            Some(())
        })?;
        (self.steering, self.throttle, self.braking) = out;
        self.controllers = Some(c);
        Some(())
    }
}

/// Model-exchange `FMU_PathFollowerDriver`. The states are the integrals of
/// the signed lateral error (m s) and of the speed error (m).
///
/// By default the derivatives are those errors and `err_long` is the second
/// state. With `compiled_quirks` the unit behaves as compiled:
/// `getDerivativesIMPL` returns the states themselves and `err_long` and
/// `der(err_long)` are bound to the first state and its derivative.
#[derive(Clone, Debug)]
pub struct PathFollowerModex {
    resources: Vec<(String, String)>,
    pub path_file: String,
    pub look_ahead_dist: f64,
    pub gains_steering: [f64; 2],
    pub throttle_threshold: f64,
    pub gains_speed: [f64; 2],
    pub ref_frame: [f64; 14],
    pub target_speed: f64,
    pub steering: f64,
    pub throttle: f64,
    pub braking: f64,
    pub sentinel_loc: [f64; 3],
    pub target_loc: [f64; 3],
    q: [f64; 2],
    qd: [f64; 2],
    errors: [f64; 2],
    path: Option<(BezierCurve, usize)>,
    pub compiled_quirks: bool,
}

impl PathFollowerModex {
    pub fn new(resources: Vec<(String, String)>) -> Option<Self> {
        if resources.len() > 8
            || resources
                .iter()
                .any(|(n, t)| n.len() > 256 || t.len() > MAX_PATH_TEXT)
        {
            return None;
        }
        Some(Self {
            resources,
            path_file: format!("{RESOURCES}{PATH_FILE}"),
            look_ahead_dist: 5.,
            gains_steering: [0.8, 0.],
            throttle_threshold: 0.2,
            gains_speed: [0.4, 0.],
            ref_frame: identity_frame(),
            target_speed: 0.,
            steering: 0.,
            throttle: 0.,
            braking: 0.,
            sentinel_loc: [0.; 3],
            target_loc: [0.; 3],
            q: [0.; 2],
            qd: [0.; 2],
            errors: [0.; 2],
            path: None,
            compiled_quirks: false,
        })
    }

    fn long_index(&self) -> usize {
        if self.compiled_quirks {
            0
        } else {
            1
        }
    }

    /// `CalculateLateralControlerOutputs`.
    fn lateral(&mut self) -> Option<()> {
        let (path, segment) = self.path.as_mut()?;
        let f = pose(&self.ref_frame);
        let sentinel = f.position + f.rotation.rotate(Vec3::X * self.look_ahead_dist);
        let (hit, _) = path.track_segment(*segment, sentinel)?;
        *segment = hit.segment;
        let target = hit.position;
        let flat = |v: Vec3| Vec3::new(v.x, v.y, 0.);
        let err = flat(target - sentinel);
        let side = flat(sentinel - f.position)
            .cross(flat(target - f.position))
            .z;
        let sign = if side > 0. {
            1.
        } else if side < 0. {
            -1.
        } else {
            0.
        };
        let err_p = sign * err.dot(err).sqrt();
        let out = self.gains_steering[0] * err_p + self.gains_steering[1] * self.q[0];
        self.sentinel_loc = [sentinel.x, sentinel.y, sentinel.z];
        self.target_loc = [target.x, target.y, target.z];
        self.steering = out.clamp(-1., 1.);
        self.errors[0] = err_p;
        Some(())
    }

    /// `CalculateLongitudinalControlerOutputs`.
    fn longitudinal(&mut self) {
        let f = pose(&self.ref_frame);
        let axis = f.rotation.rotate(Vec3::X);
        let speed = Vec3::new(self.ref_frame[7], self.ref_frame[8], self.ref_frame[9]).dot(axis);
        let err_p = self.target_speed - speed;
        let out = (self.gains_speed[0] * err_p + self.gains_speed[1] * self.q[1]).clamp(-1., 1.);
        (self.throttle, self.braking) = pedals(out, self.throttle, self.throttle_threshold);
        self.errors[1] = err_p;
    }
}

impl Model for PathFollowerModex {
    fn table(&self) -> Result<Exporter, String> {
        let mut e = Exporter::new(Version::Fmi2, "FMU2me_PathFollowerDriver", "", false, true);
        e.add(
            "path_file",
            Value::Text(self.path_file.clone()),
            "1",
            "path specififcation file",
            C::Parameter,
            V::Fixed,
            None,
        )?;
        let reals = [
            (
                "look_ahead_dist",
                self.look_ahead_dist,
                "lookahead distance, steering controller",
            ),
            (
                "Kp_steering",
                self.gains_steering[0],
                "proportional gain, steering controller",
            ),
            (
                "Ki_steering",
                self.gains_steering[1],
                "integral gain, steering controller",
            ),
            (
                "throttle_threshold",
                self.throttle_threshold,
                "threshold for throttle/brake control, speed controller",
            ),
            (
                "Kp_speed",
                self.gains_speed[0],
                "proportional gain, speed controller",
            ),
            (
                "Ki_speed",
                self.gains_speed[1],
                "integral gain, speed controller",
            ),
        ];
        for (n, v, t) in reals {
            e.add(n, Value::Real(v), "1", t, C::Parameter, V::Fixed, None)?;
        }
        e.add_family(
            &frame_family(&self.ref_frame),
            "ref_frame",
            "m",
            "m/s",
            "reference frame",
            C::Input,
            V::Continuous,
            None,
        )?;
        e.add(
            "target_speed",
            Value::Real(self.target_speed),
            "m/s",
            "target speed",
            C::Input,
            V::Continuous,
            None,
        )?;
        for (n, v, t) in [
            ("steering", self.steering, "steering command"),
            ("throttle", self.throttle, "throttle command"),
            ("braking", self.braking, "braking command"),
        ] {
            e.add(
                n,
                Value::Real(v),
                "1",
                t,
                C::Output,
                V::Continuous,
                Some(Initial::Exact),
            )?;
        }
        let exact = Some(Initial::Exact);
        e.add_family(
            &Family::Vector(self.sentinel_loc),
            "sentinel_loc",
            "m",
            "",
            "sentinel location",
            C::Output,
            V::Continuous,
            exact,
        )?;
        e.add_family(
            &Family::Vector(self.target_loc),
            "target_loc",
            "m",
            "",
            "target location",
            C::Output,
            V::Continuous,
            exact,
        )?;
        e.add(
            "err_lat",
            Value::Real(self.q[0]),
            "1",
            "lateral integral error",
            C::Output,
            V::Continuous,
            exact,
        )?;
        e.add(
            "err_long",
            Value::Real(self.q[self.long_index()]),
            "1",
            "longitudinal integral error",
            C::Output,
            V::Continuous,
            exact,
        )?;
        let calc = Some(Initial::Calculated);
        e.add(
            "der(err_lat)",
            Value::Real(self.qd[0]),
            "1",
            "derivative of lateral integral error",
            C::Local,
            V::Continuous,
            calc,
        )?;
        e.add(
            "der(err_long)",
            Value::Real(self.qd[self.long_index()]),
            "1",
            "derivative of longitudinal integral error",
            C::Local,
            V::Continuous,
            calc,
        )?;
        e.declare_derivative("der(err_lat)", "err_lat", &["err_lat"])?;
        e.declare_derivative("der(err_long)", "err_long", &["err_long"])?;
        Ok(e)
    }

    fn get(&self, name: &str) -> Option<Value> {
        let r = |x: f64| Some(Value::Real(x));
        let vec3 = |prefix: &str, v: &[f64; 3]| {
            let i = name
                .strip_prefix(prefix)?
                .strip_prefix('.')
                .and_then(|c| ["x", "y", "z"].iter().position(|k| *k == c))?;
            r(v[i])
        };
        match name {
            "path_file" => Some(Value::Text(self.path_file.clone())),
            "look_ahead_dist" => r(self.look_ahead_dist),
            "Kp_steering" => r(self.gains_steering[0]),
            "Ki_steering" => r(self.gains_steering[1]),
            "throttle_threshold" => r(self.throttle_threshold),
            "Kp_speed" => r(self.gains_speed[0]),
            "Ki_speed" => r(self.gains_speed[1]),
            "target_speed" => r(self.target_speed),
            "steering" => r(self.steering),
            "throttle" => r(self.throttle),
            "braking" => r(self.braking),
            "err_lat" => r(self.q[0]),
            "err_long" => r(self.q[self.long_index()]),
            "der(err_lat)" => r(self.qd[0]),
            "der(err_long)" => r(self.qd[self.long_index()]),
            _ => vec3("sentinel_loc", &self.sentinel_loc)
                .or_else(|| vec3("target_loc", &self.target_loc))
                .or_else(|| component(name, "ref_frame", FRAME).and_then(|i| r(self.ref_frame[i]))),
        }
    }

    fn set(&mut self, name: &str, value: Value) -> Option<()> {
        if let ("path_file", Value::Text(t)) = (name, &value) {
            if t.len() > 4096 {
                return None;
            }
            self.path_file = t.clone();
            return Some(());
        }
        let x = real(value)?;
        let long = self.long_index();
        let slot = match name {
            "look_ahead_dist" => &mut self.look_ahead_dist,
            "Kp_steering" => &mut self.gains_steering[0],
            "Ki_steering" => &mut self.gains_steering[1],
            "throttle_threshold" => &mut self.throttle_threshold,
            "Kp_speed" => &mut self.gains_speed[0],
            "Ki_speed" => &mut self.gains_speed[1],
            "target_speed" => &mut self.target_speed,
            "steering" => &mut self.steering,
            "throttle" => &mut self.throttle,
            "braking" => &mut self.braking,
            "err_lat" => &mut self.q[0],
            "err_long" => &mut self.q[long],
            _ => &mut self.ref_frame[component(name, "ref_frame", FRAME)?],
        };
        *slot = x;
        Some(())
    }

    fn initialize(&mut self) -> Option<()> {
        let path = load_path(&self.resources, &self.path_file)?;
        self.path = Some((path, 0));
        Some(())
    }

    fn synchronize(&mut self, _time: f64) {}

    fn outputs(&mut self) {
        if self.lateral().is_some() {
            self.longitudinal();
        }
    }

    fn advance(&mut self, _time: &mut f64, _current: f64, _interval: f64) -> Option<()> {
        None
    }

    fn states(&self) -> Vec<f64> {
        self.q.to_vec()
    }

    fn set_states(&mut self, x: &[f64]) -> Option<()> {
        let [a, b] = x else { return None };
        self.q = [*a, *b];
        Some(())
    }

    fn derivatives(&mut self) -> Vec<f64> {
        if self.compiled_quirks {
            self.qd = self.q;
        } else {
            // The errors of the current inputs, computed as the post-step callback does.
            let saved = (
                self.steering,
                self.throttle,
                self.braking,
                self.sentinel_loc,
                self.target_loc,
                self.path.clone(),
            );
            if self.lateral().is_some() {
                self.longitudinal();
            }
            (
                self.steering,
                self.throttle,
                self.braking,
                self.sentinel_loc,
                self.target_loc,
                self.path,
            ) = saved;
            self.qd = self.errors;
        }
        self.qd.to_vec()
    }
}
