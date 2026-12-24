//! The extended, simple-realistic, Stanley and pure-pursuit path steering
//! controllers of `src/chrono_vehicle/utils/ChSteeringController.{h,cpp}`,
//! plus a sum type that lets a driver hold any of the five controllers.
//!
//! The world frame is ISO: Z is vertical and vehicle-local X is forward.
//! Lengths are in metres, angles in radians and speeds in m/s. Every `advance`
//! call is transactional: it returns `None` and leaves the controller unchanged
//! for a nonfinite frame, a nonpositive step or an overflowing result.
//!
//! Four defects of the C++ classes are not reproduced; each paragraph names the
//! documented behaviour that replaces it.
//!
//! * `ChPathSteeringControllerPP::CalcTargetLocation` never calls the path
//!   tracker, so the C++ target stays at the world origin. Its `alpha` is a
//!   cross product in m² passed to `sin`. Here the target is tracked and the
//!   argument is the signed angle between the chassis heading and the target.
//! * `ChPathSteeringControllerSR::OnReset` clears the gains, and a closed path
//!   whose segments contain no projection of the sentinel loops for ever. Here
//!   a reset keeps the gains and the search stops after one lap.
//! * `ChPathSteeringControllerXT::CalcHeadingError` takes the length of an
//!   already normalised velocity, so the 1 m/s test depends on rounding and a
//!   standing vehicle takes world +X as its heading. Here the horizontal
//!   speed is tested first: below 1 m/s the chassis heading is used.
//! * The Stanley 30 s timer clears the last error but not the integral in the
//!   C++ code, although the header says that the integral is reset every 30 s
//!   to avoid wind-up. Here the timer clears both.

use super::steering::{PathSteering, SteeringSample};
use crate::{
    curve::BezierCurve,
    driver::DataLog,
    filters::{Pdt1Filter, Pt1Filter},
    functions::sine_step,
    kinematics::MovingFrame,
    math::{Frame, Vec3},
    vehicle_json::Object,
};

const GRAVITY: f64 = 9.81;
/// A path with a curvature below this radius reciprocal counts as straight.
const XT_STRAIGHT_RADIUS: f64 = 100_000.0;
/// Reaction delay of the extended controller, in seconds.
const XT_DELAY: f64 = 30.0 / 1000.0;
/// Stanley integral timer, in seconds.
const STANLEY_TIMER: f64 = 30.0;

fn valid_step(step: f64) -> bool {
    step.is_finite() && step > 0.
}

/// `ChWorldFrame::Project` for the ISO frame: `v - (Z·v) Z`, with the
/// arithmetic of the C++ function. A non-finite vertical component makes the
/// horizontal components NaN, as in C++.
fn project(v: Vec3) -> Vec3 {
    crate::vehicle_core::WorldFrame::iso().project(v)
}

/// Sentinel point at a signed look-ahead distance along the vehicle X axis.
pub(super) fn sentinel(pose: Frame, distance: f64) -> Option<Vec3> {
    let norm = pose.rotation.norm();
    if !norm.is_finite() || norm < f64::MIN_POSITIVE {
        return None;
    }
    let p = pose.position + pose.rotation.normalized().rotate(Vec3::X * distance);
    p.is_finite().then_some(p)
}

/// Signed horizontal distance between sentinel and target. The sign is that of
/// the vertical component of sentinel-vector cross target-vector.
fn signed_error(position: Vec3, sentinel: Vec3, target: Vec3) -> Option<f64> {
    let offset = target - sentinel;
    let side = (sentinel - position).cross(target - position).z;
    if !side.is_finite() {
        return None;
    }
    Some(if side == 0. {
        0.
    } else {
        crate::math::hypot(offset.x, offset.y).copysign(side)
    })
}

fn forward_speed(frame: &MovingFrame) -> f64 {
    frame
        .velocity
        .dot(frame.frame.rotation.normalized().rotate(Vec3::X))
}

fn checked_input(frame: &MovingFrame, step: f64) -> bool {
    frame.is_finite() && valid_step(step)
}

/// Shared state of `ChSteeringController`.
#[derive(Debug, Clone)]
struct Base {
    path: BezierCurve,
    lookahead: f64,
    rear: bool,
    segment: usize,
}

impl Base {
    fn new(path: BezierCurve, lookahead: f64) -> Self {
        Self {
            path,
            lookahead,
            rear: false,
            segment: 0,
        }
    }

    /// Seed the tracker at the knot nearest the sentinel.
    fn seed(&self, frame: Frame, distance: f64) -> Option<usize> {
        self.path.seed_segment(sentinel(frame, distance)?)
    }

    fn signed(&self, raw: f64) -> f64 {
        if self.rear {
            -raw
        } else {
            raw
        }
    }

    fn sample(
        &self,
        sentinel: Vec3,
        target: Vec3,
        error: f64,
        controller_output: f64,
    ) -> SteeringSample {
        let raw = self.signed(controller_output);
        SteeringSample {
            sentinel,
            target,
            error,
            raw,
            steering: raw.clamp(-1., 1.),
        }
    }
}

macro_rules! base_api {
    ($t:ty) => {
        impl $t {
            /// Rear-axle steering negates the output (default: false).
            pub fn set_rear_steering(&mut self, rear: bool) {
                self.base.rear = rear;
            }
            /// Signed look-ahead distance in metres, finite.
            pub fn set_look_ahead_distance(&mut self, distance: f64) -> bool {
                if !distance.is_finite() {
                    return false;
                }
                self.base.lookahead = distance;
                true
            }
            pub fn path(&self) -> &BezierCurve {
                &self.base.path
            }
            /// Zero-based interval of the path tracker.
            pub fn tracked_segment(&self) -> usize {
                self.base.segment
            }
        }
    };
}

fn number(object: &Object, key: &str) -> Option<f64> {
    object.number(key)
}

fn gains(root: &Object) -> Option<&Object> {
    root.object("Gains")
}

// --------------------------------------------------------------------------------------------------------------------
// Extended (XT) controller.

#[derive(Debug, Clone, Copy)]
struct XtFilters {
    heading: Pt1Filter,
    ackermann: Pt1Filter,
    lateral: Pdt1Filter,
}

/// `ChPathSteeringControllerXT`: lateral deviation through a PDT1 stage,
/// heading error and Ackermann angle through PT1 stages. Filters are built at
/// the first step, with the proportional gain of that moment, and survive a
/// reset.
#[derive(Debug, Clone)]
pub struct PathSteeringXt {
    base: Base,
    gains: [f64; 4],
    max_wheel_turn_angle: f64,
    filters: Option<XtFilters>,
    res: f64,
}
base_api!(PathSteeringXt);

impl PathSteeringXt {
    /// A nonpositive `max_wheel_turn_angle` selects the default of 25 degrees.
    pub fn new(path: BezierCurve, max_wheel_turn_angle: f64) -> Option<Self> {
        if !max_wheel_turn_angle.is_finite() {
            return None;
        }
        Some(Self {
            base: Base::new(path, 0.),
            gains: [0.4, 1., 1., 1.],
            max_wheel_turn_angle: if max_wheel_turn_angle > 0. {
                max_wheel_turn_angle
            } else {
                25f64.to_radians()
            },
            filters: None,
            res: 0.,
        })
    }

    /// Read `Gains` (`Kp`, `Wy`, `Wh`, `Wa`) and `Lookahead Distance`.
    pub fn from_json(text: &str, path: BezierCurve, max_wheel_turn_angle: f64) -> Option<Self> {
        let root = Object::parse_tabulated(text)?;
        let g = gains(&root)?;
        let mut controller = Self::new(path, max_wheel_turn_angle)?;
        controller.set_gains(
            number(g, "Kp")?,
            number(g, "Wy")?,
            number(g, "Wh")?,
            number(g, "Wa")?,
        );
        controller
            .set_look_ahead_distance(number(&root, "Lookahead Distance")?)
            .then_some(controller)
    }

    /// Proportional gain and weights of lateral, heading and Ackermann
    /// channels. The proportional gain has no effect after the first step.
    pub fn set_gains(&mut self, kp: f64, wy: f64, wh: f64, wa: f64) -> bool {
        let gains = [kp, wy, wh, wa];
        if !gains.into_iter().all(f64::is_finite) {
            return false;
        }
        self.gains = gains;
        true
    }

    /// Clear the tracker, the last output and the sentinel.
    pub fn reset(&mut self, frame: Frame) -> Option<()> {
        self.base.segment = self.base.seed(frame, self.base.lookahead)?;
        self.res = 0.;
        Some(())
    }

    pub fn advance(&mut self, frame: MovingFrame, _time: f64, step: f64) -> Option<SteeringSample> {
        if !checked_input(&frame, step) {
            return None;
        }
        let pose = frame.frame;
        let sentinel = sentinel(pose, self.base.lookahead)?;
        let (hit, _) = self.base.path.track_segment(self.base.segment, sentinel)?;
        let [tangent, normal, _] = hit.tracker_axes()?;
        let curvature = hit.curvature()?;
        let [kp, wy, wh, wa] = self.gains;
        let mut filters = match self.filters {
            Some(f) => f,
            None => XtFilters {
                heading: Pt1Filter::new(step, XT_DELAY, 1.)?,
                ackermann: Pt1Filter::new(step, XT_DELAY, 1.)?,
                lateral: Pdt1Filter::new(step, 0.3, 0.15, kp)?,
            },
        };
        let y_err = signed_error(pose.position, sentinel, hit.position)?;
        let y_out = filters.lateral.filter(y_err);
        let rotation = pose.rotation.normalized();
        let h_err = xt_heading_error(frame.velocity, rotation.rotate(Vec3::X), tangent);
        let h_out = filters.heading.filter(h_err);
        let a_out = filters
            .ackermann
            .filter((self.res * self.max_wheel_turn_angle).sin());
        let res = wy * y_out + wh * h_out + wa * a_out;
        // Counter-steer constraint: a left bend allows left steering only.
        let res = match curvature_code(rotation.rotate(Vec3::Y), normal, curvature) {
            1 => res.clamp(0., 1.),
            -1 => res.clamp(-1., 0.),
            _ => res.clamp(-1., 1.),
        };
        if !res.is_finite() {
            return None;
        }
        self.base.segment = hit.segment;
        self.filters = Some(filters);
        self.res = res;
        Some(self.base.sample(sentinel, hit.position, y_err, res))
    }
}

/// Signed angle between the travel direction and the path tangent. Below
/// 1 m/s of horizontal speed the travel direction is the chassis heading.
fn xt_heading_error(velocity: Vec3, heading: Vec3, tangent: Vec3) -> f64 {
    let horizontal = project(velocity);
    let a = if horizontal.norm() < 1. {
        project(heading).normalized()
    } else {
        horizontal.normalized()
    };
    let b = project(tangent).normalized();
    // A path driven against its direction has a tangent pointing backwards.
    let cross = if (a - b).norm() < 1. {
        a.cross(b)
    } else {
        a.cross(-b)
    };
    cross.z.clamp(-1., 1.).asin()
}

/// 1 in a left bend, -1 in a right bend and 0 on a straight section.
fn curvature_code(vehicle_left: Vec3, path_left: Vec3, curvature: f64) -> i32 {
    let a = project(vehicle_left).normalized();
    let b = project(path_left).normalized();
    if curvature <= 1. / XT_STRAIGHT_RADIUS {
        0
    } else if (a - b).norm() < 1. {
        1
    } else {
        -1
    }
}

// --------------------------------------------------------------------------------------------------------------------
// Simple-realistic (SR) controller.

/// The polyline through the path points that the SR controller and the human
/// driver project onto. Interval `i` runs from point `i` to point `i + 1`; the
/// last interval closes the loop, or repeats the previous direction.
#[derive(Debug, Clone)]
pub(crate) struct Polyline {
    pub(crate) closed: bool,
    pub(crate) points: Vec<Vec3>,
    pub(crate) directions: Vec<Vec3>,
    pub(crate) unit: Vec<Vec3>,
}

impl Polyline {
    pub(crate) fn new(path: &BezierCurve, closed: bool) -> Self {
        let points: Vec<Vec3> = path.points().collect();
        let np = points.len();
        let directions: Vec<Vec3> = (0..np)
            .map(|i| match (i + 1 < np, closed) {
                (true, _) => points[i + 1] - points[i],
                (false, true) => points[0] - points[np - 1],
                (false, false) => points[np - 1] - points[np - 2],
            })
            .collect();
        let unit = directions.iter().map(|d| d.normalized()).collect();
        Self {
            closed,
            points,
            directions,
            unit,
        }
    }

    /// Interval, sentinel offset from its start and distance along it,
    /// starting from interval `index`. An open path advances at most one
    /// interval per call. A closed path searches at most one lap and then falls
    /// back on the nearest interval, where the C++ loop would not terminate.
    pub(crate) fn locate(&self, index: usize, sentinel: Vec3) -> Option<(usize, Vec3, f64)> {
        let np = self.points.len();
        let evaluate = |i: usize| {
            let pt = sentinel - self.points[i];
            (pt, self.directions[i].norm(), pt.dot(self.unit[i]).abs())
        };
        let mut index = index;
        let (mut pt, mut rt, mut t) = evaluate(index);
        if t >= rt {
            let mut advanced = 0;
            while t > rt {
                index += 1;
                if self.closed {
                    if index == np {
                        index = 0;
                    }
                    (pt, rt, t) = evaluate(index);
                    advanced += 1;
                    if advanced == np {
                        return self.nearest_interval(sentinel);
                    }
                } else {
                    if index == np {
                        index = np - 1;
                    }
                    (pt, _, t) = evaluate(index);
                    break;
                }
            }
        }
        (pt.is_finite() && t.is_finite()).then_some((index, pt, t))
    }

    fn nearest_interval(&self, sentinel: Vec3) -> Option<(usize, Vec3, f64)> {
        (0..self.points.len())
            .map(|i| {
                let pt = sentinel - self.points[i];
                let t = pt.dot(self.unit[i]).clamp(0., self.directions[i].norm());
                (i, pt, t, (pt - self.unit[i] * t).norm_squared())
            })
            .filter(|c| c.3.is_finite())
            .min_by(|a, b| a.3.total_cmp(&b.3))
            .map(|(i, pt, t, _)| (i, pt, t))
    }
}

/// `ChPathSteeringControllerSR`: preview point from the bicycle-model arc and
/// a projection onto the polyline through the path points.
#[derive(Debug, Clone)]
pub struct PathSteeringSr {
    base: Base,
    line: Polyline,
    klat: f64,
    kug: f64,
    preview: f64,
    wheelbase: f64,
    delta: f64,
    delta_max: f64,
    umin: f64,
    index: usize,
}
base_api!(PathSteeringSr);

impl PathSteeringSr {
    /// `closed` joins the last point to the first. `max_wheel_turn_angle` and
    /// `axle_space` must be positive. The controller engages above 2 m/s.
    pub fn new(
        path: BezierCurve,
        closed: bool,
        max_wheel_turn_angle: f64,
        axle_space: f64,
    ) -> Option<Self> {
        if !(max_wheel_turn_angle.is_finite()
            && max_wheel_turn_angle > 0.
            && axle_space.is_finite()
            && axle_space > 0.)
        {
            return None;
        }
        Some(Self {
            line: Polyline::new(&path, closed),
            base: Base::new(path, 0.),
            klat: 0.,
            kug: 0.,
            preview: 0.5,
            wheelbase: axle_space,
            delta: 0.,
            delta_max: max_wheel_turn_angle,
            umin: 2.,
            index: 0,
        })
    }

    /// Read `Gains` (`Klat`, `Kug`) and `Preview Time`. As in the C++ file
    /// constructor the controller engages above 1 m/s.
    pub fn from_json(
        text: &str,
        path: BezierCurve,
        closed: bool,
        max_wheel_turn_angle: f64,
        axle_space: f64,
    ) -> Option<Self> {
        let root = Object::parse_tabulated(text)?;
        let g = gains(&root)?;
        let (klat, kug, preview) = (
            number(g, "Klat")?,
            number(g, "Kug")?,
            number(&root, "Preview Time")?,
        );
        if ![klat, kug, preview].into_iter().all(f64::is_finite) {
            return None;
        }
        let mut controller = Self::new(path, closed, max_wheel_turn_angle, axle_space)?;
        controller.umin = 1.;
        controller.klat = klat;
        controller.kug = kug;
        controller.preview = preview;
        Some(controller)
    }

    /// `Klat` is made positive and `Kug` is limited to 0..5 degrees per g.
    pub fn set_gains(&mut self, klat: f64, kug: f64) -> bool {
        if !klat.is_finite() || !kug.is_finite() {
            return false;
        }
        self.klat = klat.abs();
        self.kug = kug.clamp(0., 5.);
        true
    }

    /// Preview time in seconds, limited to 0.2..4.
    pub fn set_preview_time(&mut self, time: f64) -> bool {
        if !time.is_finite() {
            return false;
        }
        self.preview = time.clamp(0.2, 4.);
        true
    }

    /// Clear the steering angle and the interval index. The gains are kept.
    pub fn reset(&mut self, frame: Frame) -> Option<()> {
        sentinel(frame, self.base.lookahead)?;
        self.delta = 0.;
        self.index = 0;
        Some(())
    }

    /// Index of the polyline interval that carries the target.
    pub fn interval(&self) -> usize {
        self.index
    }

    pub fn advance(&mut self, frame: MovingFrame, _time: f64, step: f64) -> Option<SteeringSample> {
        if !checked_input(&frame, step) {
            return None;
        }
        let pose = frame.frame;
        sentinel(pose, 0.)?;
        let rotation = pose.rotation.normalized();
        let u = forward_speed(&frame);
        let n_g = project(rotation.rotate(Vec3::Y)).normalized();
        let factor = u.max(self.umin) * self.preview;
        let ahead = pose.position + rotation.rotate(Vec3::X * factor);
        let sentinel = if self.delta == 0. {
            ahead
        } else {
            // The turn radius follows from the bicycle model with understeer gradient in deg/g.
            let radius = (self.wheelbase + self.kug.to_radians() * u * u / GRAVITY) / self.delta;
            let theta = u * self.preview / radius;
            let (s, c) = theta.sin_cos();
            let turned = Vec3::new(c * n_g.x - s * n_g.y, s * n_g.x + c * n_g.y, n_g.z);
            ahead + radius * (n_g - turned)
        };
        let (index, point, t) = self.line.locate(self.index, sentinel)?;
        let target = self.line.points[index] + self.line.unit[index] * t;
        let normal = self.line.unit[index].cross(Vec3::Z);
        let err = point.dot(normal);
        let delta = if u >= self.umin {
            (self.delta + self.klat * err).clamp(-self.delta_max, self.delta_max)
        } else {
            self.delta
        };
        let output = delta / self.delta_max;
        if !(output.is_finite() && target.is_finite() && sentinel.is_finite()) {
            return None;
        }
        self.index = index;
        self.delta = delta;
        Some(self.base.sample(sentinel, target, err, output))
    }
}

// --------------------------------------------------------------------------------------------------------------------
// Stanley controller.

/// `ChPathSteeringControllerStanley`: heading error plus the arc tangent of the
/// cross-track error, a speed-scaled damping term, an integral term and a
/// 0.4 s lag on the output.
#[derive(Debug, Clone)]
pub struct PathSteeringStanley {
    base: Base,
    kp: f64,
    ki: f64,
    kd: f64,
    delta: f64,
    delta_max: f64,
    umin: f64,
    timer: f64,
    dead_zone: f64,
    delay_time: f64,
    delay: Option<Pt1Filter>,
    err: f64,
    integral: f64,
}
base_api!(PathSteeringStanley);

impl PathSteeringStanley {
    /// `max_wheel_turn_angle` must be positive. The gains start at zero.
    pub fn new(path: BezierCurve, max_wheel_turn_angle: f64) -> Option<Self> {
        (max_wheel_turn_angle.is_finite() && max_wheel_turn_angle > 0.).then(|| Self {
            base: Base::new(path, 0.),
            kp: 0.,
            ki: 0.,
            kd: 0.,
            delta: 0.,
            delta_max: max_wheel_turn_angle,
            umin: 1.,
            timer: STANLEY_TIMER,
            dead_zone: 0.,
            delay_time: 0.4,
            delay: None,
            err: 0.,
            integral: 0.,
        })
    }

    /// Read `Gains` (`Kp`, `Ki`, `Kd`) and the optional `Lookahead Distance`
    /// and `Dead Zone`. File values are used as written.
    pub fn from_json(text: &str, path: BezierCurve, max_wheel_turn_angle: f64) -> Option<Self> {
        let root = Object::parse_tabulated(text)?;
        let g = gains(&root)?;
        let (kp, kd, ki) = (number(g, "Kp")?, number(g, "Kd")?, number(g, "Ki")?);
        let mut controller = Self::new(path, max_wheel_turn_angle)?;
        if ![kp, kd, ki].into_iter().all(f64::is_finite) {
            return None;
        }
        (controller.kp, controller.kd, controller.ki) = (kp, kd, ki);
        if root.contains("Lookahead Distance")
            && !controller.set_look_ahead_distance(number(&root, "Lookahead Distance")?)
        {
            return None;
        }
        if root.contains("Dead Zone") {
            let zone = number(&root, "Dead Zone")?;
            if !zone.is_finite() {
                return None;
            }
            controller.dead_zone = zone;
        }
        Some(controller)
    }

    /// Absolute values of the three gains are stored.
    pub fn set_gains(&mut self, kp: f64, ki: f64, kd: f64) -> bool {
        if ![kp, ki, kd].into_iter().all(f64::is_finite) {
            return false;
        }
        (self.kp, self.ki, self.kd) = (kp.abs(), ki.abs(), kd.abs());
        true
    }

    /// Lateral band without reaction, in metres. The magnitude is stored.
    pub fn set_dead_zone(&mut self, zone: f64) -> bool {
        if !zone.is_finite() {
            return false;
        }
        self.dead_zone = zone.abs();
        true
    }

    /// Clear the tracker, the steering angle, the last error and the integral.
    /// The lag filter and the 30 s timer continue.
    pub fn reset(&mut self, frame: Frame) -> Option<()> {
        self.base.segment = self.base.seed(frame, self.base.lookahead)?;
        self.delta = 0.;
        self.err = 0.;
        self.integral = 0.;
        Some(())
    }

    pub fn advance(&mut self, frame: MovingFrame, _time: f64, step: f64) -> Option<SteeringSample> {
        if !checked_input(&frame, step) {
            return None;
        }
        let pose = frame.frame;
        let u = forward_speed(&frame);
        let sentinel = sentinel(pose, self.base.lookahead)?;
        let (hit, _) = self.base.path.track_segment(self.base.segment, sentinel)?;
        let [tangent, ..] = hit.tracker_axes()?;
        let mut delay = match self.delay {
            Some(f) => f,
            None => Pt1Filter::new(step, self.delay_time, 1.)?,
        };
        let mut err = signed_error(pose.position, sentinel, hit.position)?;
        if self.dead_zone > 0. {
            err *= sine_step(err.abs(), self.dead_zone, 0., 2. * self.dead_zone, 1.)[0];
        }
        // ChClamp(u, umin, u) raises a speed below umin to umin.
        let engaged = if u < self.umin { self.umin } else { u };
        let arc = (self.kp * err / engaged).atan();
        let err_dot = -u * arc.sin();
        let integral = self.integral + (err + self.err) * step / 2.;
        let h_err = heading_error(pose.rotation.normalized().rotate(Vec3::X), tangent);
        let delta = h_err + arc + self.kd * err_dot + self.ki * integral;
        let steer = (delta / self.delta_max).clamp(-1., 1.);
        let output = delay.filter(steer);
        if !(output.is_finite() && integral.is_finite()) {
            return None;
        }
        // The timer resets the error history and the integral against wind-up.
        let mut timer = self.timer - step;
        let (mut last, mut kept) = (err, integral);
        if timer <= 0. {
            timer = STANLEY_TIMER;
            (last, kept) = (0., 0.);
        }
        self.base.segment = hit.segment;
        self.delay = Some(delay);
        self.delta = delta;
        self.integral = kept;
        self.err = last;
        self.timer = timer;
        Some(self.base.sample(sentinel, hit.position, err, output))
    }
}

/// Signed angle from the heading to the path tangent, both projected onto
/// the horizontal plane.
fn heading_error(heading: Vec3, tangent: Vec3) -> f64 {
    let a = project(heading).normalized();
    let b = project(tangent).normalized();
    a.cross(b).z.clamp(-1., 1.).asin()
}

// --------------------------------------------------------------------------------------------------------------------
// Pure-pursuit controller.

/// `ChPathSteeringControllerPP`: the wheel angle that moves the front axle
/// onto the tracked target along a circular arc.
#[derive(Debug, Clone)]
pub struct PathSteeringPp {
    base: Base,
    kdd: f64,
    delta_max: f64,
    wheelbase: f64,
    start_speed: f64,
}
base_api!(PathSteeringPp);

impl PathSteeringPp {
    /// `max_wheel_turn_angle` and `wheel_base` must be positive. The
    /// preview distance starts at zero and the controller engages at 2 m/s.
    pub fn new(path: BezierCurve, max_wheel_turn_angle: f64, wheel_base: f64) -> Option<Self> {
        (max_wheel_turn_angle.is_finite()
            && max_wheel_turn_angle > 0.
            && wheel_base.is_finite()
            && wheel_base > 0.)
            .then(|| Self {
                base: Base::new(path, 0.),
                kdd: 0.,
                delta_max: max_wheel_turn_angle,
                wheelbase: wheel_base,
                start_speed: 2.,
            })
    }

    /// Optional keys: `Kdd` (default 0), `Vstart` (default 2) and
    /// `Lookahead Distance` (default 5 m).
    pub fn from_json(
        text: &str,
        path: BezierCurve,
        max_wheel_turn_angle: f64,
        wheel_base: f64,
    ) -> Option<Self> {
        let root = Object::parse_tabulated(text)?;
        let mut controller = Self::new(path, max_wheel_turn_angle, wheel_base)?;
        let ok = controller.set_gain(root.number_or("Kdd", 0.)?)
            && controller.set_start_speed(root.number_or("Vstart", 2.)?)
            && controller.set_look_ahead_distance(root.number_or("Lookahead Distance", 5.)?);
        ok.then_some(controller)
    }

    /// Speed gain of the preview distance, in seconds.
    pub fn set_gain(&mut self, kdd: f64) -> bool {
        if !kdd.is_finite() {
            return false;
        }
        self.kdd = kdd;
        true
    }

    /// Minimum preview distance in metres.
    pub fn set_preview_distance(&mut self, distance: f64) -> bool {
        self.set_look_ahead_distance(distance)
    }

    /// Speed at which the controller is fully engaged, in m/s, not negative.
    pub fn set_start_speed(&mut self, speed: f64) -> bool {
        if !speed.is_finite() || speed < 0. {
            return false;
        }
        self.start_speed = speed;
        true
    }

    pub fn reset(&mut self, frame: Frame) -> Option<()> {
        self.base.segment = self.base.seed(frame, self.base.lookahead)?;
        Some(())
    }

    pub fn advance(&mut self, frame: MovingFrame, _time: f64, step: f64) -> Option<SteeringSample> {
        if !checked_input(&frame, step) {
            return None;
        }
        let pose = frame.frame;
        let u = forward_speed(&frame);
        // std::max(a, b) keeps a unless a < b.
        let speed_distance = self.kdd * u;
        let distance = if speed_distance < self.base.lookahead {
            self.base.lookahead
        } else {
            speed_distance
        };
        let sentinel = sentinel(pose, distance)?;
        let (hit, _) = self.base.path.track_segment(self.base.segment, sentinel)?;
        let heading = project(pose.rotation.normalized().rotate(Vec3::X)).normalized();
        let to_target = project(hit.position - pose.position);
        // Below the start speed a standing vehicle must not steer.
        let engagement = if self.start_speed > 0. {
            sine_step(u, 0., 0., self.start_speed, 1.)[0]
        } else {
            f64::from(u > 0.)
        };
        let alpha = engagement * heading.cross(to_target).z.atan2(heading.dot(to_target));
        let wheel = (2. * self.wheelbase * alpha.sin() / (self.wheelbase + distance)).atan();
        let output = wheel.clamp(-self.delta_max, self.delta_max) / self.delta_max;
        let error = signed_error(pose.position, sentinel, hit.position)?;
        if !output.is_finite() {
            return None;
        }
        self.base.segment = hit.segment;
        Some(self.base.sample(sentinel, hit.position, error, output))
    }
}

// --------------------------------------------------------------------------------------------------------------------

/// Any of the five path steering controllers.
#[derive(Debug, Clone)]
pub enum SteeringController {
    Pid(PathSteering),
    Xt(PathSteeringXt),
    Sr(PathSteeringSr),
    Stanley(PathSteeringStanley),
    Pp(PathSteeringPp),
}

macro_rules! from_controller {
    ($($variant:ident($t:ty)),*) => {$(
        impl From<$t> for SteeringController {
            fn from(c: $t) -> Self {
                Self::$variant(c)
            }
        }
    )*};
}
from_controller!(
    Pid(PathSteering),
    Xt(PathSteeringXt),
    Sr(PathSteeringSr),
    Stanley(PathSteeringStanley),
    Pp(PathSteeringPp)
);

impl SteeringController {
    /// `GetPath`.
    pub fn path(&self) -> &BezierCurve {
        match self {
            Self::Pid(c) => c.path(),
            Self::Xt(c) => c.path(),
            Self::Sr(c) => c.path(),
            Self::Stanley(c) => c.path(),
            Self::Pp(c) => c.path(),
        }
    }

    /// Zero-based interval that the controller currently tracks.
    pub fn segment(&self) -> usize {
        match self {
            Self::Pid(c) => c.tracked_segment(),
            Self::Xt(c) => c.tracked_segment(),
            Self::Sr(c) => c.interval(),
            Self::Stanley(c) => c.tracked_segment(),
            Self::Pp(c) => c.tracked_segment(),
        }
    }

    /// Reseed the tracker at the reference frame and clear the errors.
    pub fn reset(&mut self, frame: Frame) -> Option<()> {
        match self {
            Self::Pid(c) => c.reset(frame),
            Self::Xt(c) => c.reset(frame),
            Self::Sr(c) => c.reset(frame),
            Self::Stanley(c) => c.reset(frame),
            Self::Pp(c) => c.reset(frame),
        }
    }

    /// One controller step. `time` is the simulation time in seconds and `step`
    /// the step in seconds. The velocity of `frame` is that of its origin in
    /// world axes.
    pub fn advance(&mut self, frame: MovingFrame, time: f64, step: f64) -> Option<SteeringSample> {
        match self {
            Self::Pid(c) => {
                if !frame.is_finite() {
                    return None;
                }
                c.advance(frame.frame, step)
            }
            Self::Xt(c) => c.advance(frame, time, step),
            Self::Sr(c) => c.advance(frame, time, step),
            Self::Stanley(c) => c.advance(frame, time, step),
            Self::Pp(c) => c.advance(frame, time, step),
        }
    }
}

/// A steering controller with the data collection of `ChSteeringController`:
/// time, target and sentinel of each advance.
#[derive(Debug, Clone)]
pub struct RecordedSteering {
    pub controller: SteeringController,
    pub log: DataLog,
}

impl RecordedSteering {
    pub fn new(controller: impl Into<SteeringController>) -> Self {
        Self {
            controller: controller.into(),
            log: DataLog::default(),
        }
    }

    /// [SteeringController::advance], with a row in the log while it is enabled.
    pub fn advance(&mut self, frame: MovingFrame, time: f64, step: f64) -> Option<SteeringSample> {
        if !time.is_finite() {
            return None;
        }
        let s = self.controller.advance(frame, time, step)?;
        let (t, p) = (s.target, s.sentinel);
        self.log.record(&[time, t.x, t.y, t.z, p.x, p.y, p.z]);
        Some(s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    fn line() -> BezierCurve {
        BezierCurve::new(vec![-Vec3::X * 50., Vec3::X * 50.], false).unwrap()
    }

    fn moving(position: Vec3, yaw: f64, velocity: Vec3) -> MovingFrame {
        MovingFrame {
            frame: Frame::new(position, Quat::from_axis_angle(Vec3::Z, yaw)),
            velocity,
            ..MovingFrame::default()
        }
    }

    #[test]
    fn xt_heading_uses_the_chassis_below_one_metre_per_second() {
        let heading = Vec3::new(0.2f64.cos(), 0.2f64.sin(), 0.);
        // Standing: the chassis heading is 0.2 rad left of the +X tangent, so the error is -0.2.
        assert!((xt_heading_error(Vec3::ZERO, heading, Vec3::X) + 0.2).abs() < 1e-14);
        assert!((xt_heading_error(Vec3::X * 0.9, heading, Vec3::X) + 0.2).abs() < 1e-14);
        // Vertical motion has no horizontal speed.
        assert!((xt_heading_error(Vec3::Z * 9., heading, Vec3::X) + 0.2).abs() < 1e-14);
        // Moving: the velocity direction wins over the chassis heading.
        assert_eq!(xt_heading_error(Vec3::X * 5., heading, Vec3::X), 0.);
        let drift = Vec3::new(1., 1., 0.) * 3.;
        assert!(
            (xt_heading_error(drift, heading, Vec3::X) + std::f64::consts::FRAC_PI_4).abs() < 1e-14
        );
        // Driving against the path direction: the tangent is flipped.
        assert_eq!(xt_heading_error(-Vec3::X * 4., heading, Vec3::X), 0.);
    }

    #[test]
    fn xt_first_step_follows_the_pdt1_lag_and_rear_sign_flips() {
        let dt = 0.01;
        let mut c = PathSteeringXt::new(line(), 0.5).unwrap();
        assert!(c.set_look_ahead_distance(5.));
        let frame = moving(Vec3::Y, 0., Vec3::X * 5.);
        c.reset(frame.frame).unwrap();
        let s = c.advance(frame, 0., dt).unwrap();
        // Lateral error -1 enters PD (1 + 0.3 / dt) and then the 0.15 s lag with gain 0.4.
        // The tracker returns the closest point to a few 1e-4 m, so use its error.
        assert!((s.error + 1.).abs() < 1e-3, "{s:?}");
        let expected = s.error * (1. + 0.3 / dt) * 0.4 * dt / (0.15 + dt);
        assert!((s.raw - expected).abs() < 1e-12, "{} {}", s.raw, expected);
        let mut rear = PathSteeringXt::new(line(), 0.5).unwrap();
        rear.set_look_ahead_distance(5.);
        rear.set_rear_steering(true);
        rear.reset(frame.frame).unwrap();
        assert!((rear.advance(frame, 0., dt).unwrap().raw + expected).abs() < 1e-12);
    }

    #[test]
    fn xt_files_and_rejections() {
        let text = include_str!("../../../data/vehicle/generic/driver/SteeringControllerXT.json");
        let c = PathSteeringXt::from_json(text, line(), 0.).unwrap();
        assert_eq!((c.gains, c.base.lookahead), ([0.4, 1., 1., 1.], 5.));
        assert!((c.max_wheel_turn_angle - 25f64.to_radians()).abs() < 1e-15);
        assert!(PathSteeringXt::from_json("{}", line(), 0.).is_none());
        let mut c = c;
        let frame = moving(Vec3::ZERO, 0., Vec3::X);
        c.reset(frame.frame).unwrap();
        let copy = c.clone();
        assert!(c.advance(frame, 0., 0.).is_none());
        assert!(c
            .advance(moving(Vec3::ZERO, 0., Vec3::new(f64::NAN, 0., 0.)), 0., 0.1)
            .is_none());
        assert_eq!(c.res, copy.res);
        assert!(c.filters.is_none());
    }

    #[test]
    fn sr_keeps_its_gains_through_a_reset_and_steers_toward_the_path() {
        let mut c = PathSteeringSr::new(line(), false, 1., 2.5).unwrap();
        assert!(c.set_gains(-0.5, 9.));
        assert_eq!((c.klat, c.kug), (0.5, 5.));
        let frame = moving(-Vec3::Y, 0., Vec3::X * 5.);
        c.reset(frame.frame).unwrap();
        assert_eq!((c.klat, c.kug), (0.5, 5.));
        let s = c.advance(frame, 0., 0.01).unwrap();
        // The preview point is 2.5 m ahead, so the target is (2.5, 0) and the error +1.
        assert!((s.target - Vec3::new(2.5, 0., 0.)).norm() < 1e-12);
        assert!((s.error - 1.).abs() < 1e-12 && (s.raw - 0.5).abs() < 1e-12);
        // Below the engagement speed the angle is held.
        let slow = moving(-Vec3::Y, 0., Vec3::X);
        c.reset(slow.frame).unwrap();
        assert_eq!(c.advance(slow, 0., 0.01).unwrap().raw, 0.);
        assert!(PathSteeringSr::new(line(), false, 0., 2.5).is_none());
        let text = include_str!("../../../data/vehicle/hmmwv/SteeringControllerSR.json");
        let c = PathSteeringSr::from_json(text, line(), false, 0.5, 3.).unwrap();
        assert_eq!((c.klat, c.kug, c.preview, c.umin), (0.5, 5., 0.5, 1.));
    }

    #[test]
    fn sr_search_on_a_closed_course_terminates_with_the_nearest_interval() {
        let square = BezierCurve::new(
            vec![
                Vec3::ZERO,
                Vec3::X * 10.,
                Vec3::new(10., 10., 0.),
                Vec3::Y * 10.,
            ],
            true,
        )
        .unwrap();
        let mut c = PathSteeringSr::new(square, true, 0.5, 2.5).unwrap();
        let far = moving(Vec3::new(1000., 1000., 0.), 0., Vec3::X * 10.);
        let s = c.advance(far, 0., 0.01).unwrap();
        assert!(s.target.is_finite() && s.raw.is_finite());
        // The nearest interval to a point beyond the far corner is one of the two that meet there.
        assert!([1, 2].contains(&c.interval()));
        // An open path advances at most one interval per step.
        let mut open = PathSteeringSr::new(
            BezierCurve::new(
                vec![
                    Vec3::ZERO,
                    Vec3::X,
                    Vec3::X * 2.,
                    Vec3::X * 3.,
                    Vec3::X * 4.,
                ],
                false,
            )
            .unwrap(),
            false,
            0.5,
            2.5,
        )
        .unwrap();
        open.advance(moving(Vec3::X * 3., 0., Vec3::X * 10.), 0., 0.01)
            .unwrap();
        assert_eq!(open.interval(), 1);
    }

    #[test]
    fn stanley_timer_clears_the_error_history_and_the_integral() {
        let mut c = PathSteeringStanley::new(line(), 0.5).unwrap();
        c.set_look_ahead_distance(5.);
        c.set_dead_zone(0.1);
        c.set_gains(1., 0.5, 0.);
        let quiet = moving(Vec3::new(0., 0.05, 0.), 0., Vec3::X * 5.);
        c.reset(quiet.frame).unwrap();
        // Inside the dead zone and aligned: no reaction at all.
        assert_eq!(c.advance(quiet, 0., 0.5).unwrap().raw, 0.);
        let off = moving(Vec3::Y * 2., 0., Vec3::X * 5.);
        let mut c = PathSteeringStanley::new(line(), 0.5).unwrap();
        c.set_look_ahead_distance(5.);
        c.set_gains(1., 0.5, 0.);
        c.reset(off.frame).unwrap();
        for _ in 0..29 {
            c.advance(off, 0., 1.).unwrap();
        }
        assert!(c.err != 0. && c.integral < 0.);
        let integral = c.integral;
        c.advance(off, 0., 1.).unwrap();
        // The 30 s timer clears the last error and the integral, as the header says.
        assert!(integral < 0.);
        assert_eq!((c.err, c.integral), (0., 0.));
        assert_eq!(c.timer, STANLEY_TIMER);
        // The next step integrates from zero: half a step of the new error.
        let next = c.advance(off, 0., 1.).unwrap();
        assert!((c.integral - next.error / 2.).abs() < 1e-12 && c.integral < 0.);
        assert!(next.raw.is_finite());
    }

    #[test]
    fn pure_pursuit_tracks_the_target_and_uses_the_true_angle() {
        let mut c = PathSteeringPp::new(line(), 0.6, 2.5).unwrap();
        c.set_preview_distance(5.);
        let frame = moving(-Vec3::Y, 0., Vec3::X * 10.);
        c.reset(frame.frame).unwrap();
        let s = c.advance(frame, 0., 0.01).unwrap();
        // The sentinel is (5, -1) and the tracked target is (5, 0).
        assert!((s.sentinel - Vec3::new(5., -1., 0.)).norm() < 1e-12);
        // The tracker returns the closest point to a few 1e-4 m.
        assert!((s.target - Vec3::new(5., 0., 0.)).norm() < 1e-3, "{s:?}");
        let alpha = (s.target.y + 1.).atan2(s.target.x);
        let delta = (2. * 2.5 * alpha.sin() / (2.5 + 5.)).atan();
        assert!(
            (s.raw - delta / 0.6).abs() < 1e-9,
            "{} {}",
            s.raw,
            delta / 0.6
        );
        // Standing still the vehicle does not steer.
        let still = moving(-Vec3::Y, 0., Vec3::ZERO);
        assert_eq!(c.advance(still, 0., 0.01).unwrap().raw, 0.);
        // The speed gain extends the preview distance and the output saturates.
        c.set_gain(1.);
        let fast = moving(-Vec3::Y * 20., 0., Vec3::X * 20.);
        let s = c.advance(fast, 0., 0.01).unwrap();
        assert!((s.sentinel.x - 20.).abs() < 1e-12);
        assert!(s.raw > 0. && s.raw <= 1.);
        assert!(PathSteeringPp::new(line(), 0.6, 0.).is_none());
    }

    #[test]
    fn the_sum_type_dispatches_and_accepts_the_pid_controller() {
        let pid = PathSteering::new(line(), 5., [0.5, 0., 0.], false).unwrap();
        let mut any: SteeringController = pid.clone().into();
        let frame = moving(-Vec3::Y, 0., Vec3::X * 5.);
        any.reset(frame.frame).unwrap();
        let a = any.advance(frame, 0., 0.1).unwrap();
        let mut direct = pid;
        direct.reset(frame.frame).unwrap();
        assert_eq!(a, direct.advance(frame.frame, 0.1).unwrap());
        assert!(any
            .advance(moving(Vec3::ZERO, 0., Vec3::new(f64::NAN, 0., 0.)), 0., 0.1)
            .is_none());
    }

    #[test]
    fn project_uses_the_world_frame_arithmetic() {
        let p = project(Vec3::new(-0., 2., 5.));
        assert_eq!(p, Vec3::new(0., 2., 0.));
        assert!(p.x.is_sign_negative());
        assert!(project(Vec3::new(1., 2., f64::INFINITY)).x.is_nan());
    }
}
