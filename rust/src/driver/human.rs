//! `ChHumanDriver`: a human-like driver after M.C. Best, "A simple realistic
//! driver model" (AVEC 2012). Steering previews a point on the path through
//! a bicycle-model arc. The demanded speed grows with the free distance
//! between the road borders ahead.

use super::DriverInputs;
use crate::{
    controller::Polyline,
    curve::BezierCurve,
    filters::{Butterworth, IntegralFilter, Response},
    math::{Frame, Vec3},
    vehicle_json::Object,
};

const GRAVITY: f64 = 9.81;
/// Half field of view of the driver, in radians.
const VIEW_ANGLE: f64 = 10. * std::f64::consts::PI / 180.;

/// What one step produces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HumanOutput {
    pub inputs: DriverInputs,
    /// Preview point in world coordinates.
    pub sentinel: Vec3,
    /// Projection of the preview point on the path.
    pub target: Vec3,
}

/// Statistics filters, built at the first step when the step is known.
#[derive(Clone, Debug)]
struct Statistics {
    distance: IntegralFilter,
    acceleration: Butterworth,
}

fn project(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, 0.)
}

/// ISO frame, Z vertical. Lengths in metres, speeds in m/s, angles in radians.
///
/// The longitudinal search that bounds the demanded speed stops after one pass
/// over the path points. Chrono has no such bound and does not terminate when
/// the visibility conditions hold all the way around a closed course.
#[derive(Clone, Debug)]
pub struct HumanDriver {
    closed: bool,
    line: Polyline,
    left: Vec<Vec3>,
    right: Vec<Vec3>,
    preview: f64,
    klat: f64,
    kug: f64,
    klong: f64,
    kplus: f64,
    kminus: f64,
    u0: f64,
    umax: f64,
    uthres: f64,
    index: usize,
    delta: f64,
    delta_max: f64,
    wheelbase: f64,
    statistics: Option<Statistics>,
    distance: f64,
    travel_time: f64,
    speed_max: f64,
    speed_min: f64,
    left_acc: f64,
    right_acc: f64,
    last: HumanOutput,
}

impl HumanDriver {
    /// `road_width` in metres. `max_wheel_turn_angle` and `axle_space` must
    /// be positive. Defaults follow Chrono: preview 0.5 s, `Klat` 0.1,
    /// `Kug` 0, `Klong`, `Kplus` and `Kminus` 0.1, speeds 10 to 30 m/s.
    pub fn new(
        path: BezierCurve,
        road_width: f64,
        max_wheel_turn_angle: f64,
        axle_space: f64,
    ) -> Option<Self> {
        let valid = |v: f64| v.is_finite() && v > 0.;
        if !(road_width.is_finite() && valid(max_wheel_turn_angle) && valid(axle_space)) {
            return None;
        }
        let closed = path.is_closed();
        let line = Polyline::new(&path, closed);
        // The border sides of an open course are mirrored on a closed one,
        // exactly as in `ChHumanDriver::Initialize`.
        let side = if closed { 1. } else { -1. };
        let border = |scale: f64| -> Vec<Vec3> {
            (0..line.points.len())
                .map(|i| line.points[i] + scale * line.unit[i].cross(Vec3::Z))
                .collect()
        };
        let left = border(0.5 * road_width * side);
        let right = border(-0.5 * road_width * side);
        Some(Self {
            closed,
            line,
            left,
            right,
            preview: 0.5,
            klat: 0.1,
            kug: 0.,
            klong: 0.1,
            kplus: 0.1,
            kminus: 0.1,
            u0: 10.,
            umax: 30.,
            uthres: 2.,
            index: 0,
            delta: 0.,
            delta_max: max_wheel_turn_angle,
            wheelbase: axle_space,
            statistics: None,
            distance: 0.,
            travel_time: 0.,
            speed_max: 1.0e-99,
            speed_min: 1.0e99,
            left_acc: 0.,
            right_acc: 0.,
            last: HumanOutput {
                inputs: DriverInputs::default(),
                sentinel: Vec3::ZERO,
                target: Vec3::ZERO,
            },
        })
    }

    /// Read the optional keys `Preview Time`, `Speed Range` (`MinSpeed`,
    /// `MaxSpeed`), `Lateral Gains` (`Klat`, `Kug`) and `Longitudinal Gains`
    /// (`Klong`, `Kplus`, `Kminus`). File values are used as written.
    pub fn from_json(
        text: &str,
        path: BezierCurve,
        road_width: f64,
        max_wheel_turn_angle: f64,
        axle_space: f64,
    ) -> Option<Self> {
        let root = Object::parse_tabulated(text)?;
        let mut d = Self::new(path, road_width, max_wheel_turn_angle, axle_space)?;
        let section = |key: &str| match root.contains(key) {
            true => root.object(key).map(Some),
            false => Some(None),
        };
        let value = |section: Option<&Object>, key: &str, default: f64| match section {
            Some(s) => s.number_or(key, default),
            None => Some(default),
        };
        d.preview = root.number_or("Preview Time", d.preview)?;
        let range = section("Speed Range")?;
        d.u0 = value(range, "MinSpeed", d.u0)?;
        d.umax = value(range, "MaxSpeed", d.umax)?;
        let lateral = section("Lateral Gains")?;
        d.klat = value(lateral, "Klat", d.klat)?;
        d.kug = value(lateral, "Kug", d.kug)?;
        let longitudinal = section("Longitudinal Gains")?;
        d.klong = value(longitudinal, "Klong", d.klong)?;
        d.kplus = value(longitudinal, "Kplus", d.kplus)?;
        d.kminus = value(longitudinal, "Kminus", d.kminus)?;
        [
            d.preview, d.u0, d.umax, d.klat, d.kug, d.klong, d.kplus, d.kminus,
        ]
        .into_iter()
        .all(f64::is_finite)
        .then_some(d)
    }

    /// Preview time in seconds, limited to 0.2..0.7.
    pub fn set_preview_time(&mut self, time: f64) -> bool {
        if !time.is_finite() {
            return false;
        }
        self.preview = time.clamp(0.2, 0.7);
        true
    }

    /// `Klat` is limited to 0.02..0.2 and `Kug` to 0..5 degrees per g.
    pub fn set_lateral_gains(&mut self, klat: f64, kug: f64) -> bool {
        if !klat.is_finite() || !kug.is_finite() {
            return false;
        }
        self.klat = klat.clamp(0.02, 0.2);
        self.kug = kug.clamp(0., 5.);
        true
    }

    /// `Klong` is limited to 0.05..0.2, `Kplus` and `Kminus` to 0.05..1.
    pub fn set_longitudinal_gains(&mut self, klong: f64, kplus: f64, kminus: f64) -> bool {
        if ![klong, kplus, kminus].into_iter().all(f64::is_finite) {
            return false;
        }
        self.klong = klong.clamp(0.05, 0.2);
        self.kplus = kplus.clamp(0.05, 1.);
        self.kminus = kminus.clamp(0.05, 1.);
        true
    }

    /// Lowest and highest demanded speed in m/s. Magnitudes are used and the
    /// upper limit is raised to the lower one if needed.
    pub fn set_speed_range(&mut self, u0: f64, umax: f64) -> bool {
        if !u0.is_finite() || !umax.is_finite() {
            return false;
        }
        self.u0 = u0.abs();
        self.umax = umax.abs().max(self.u0);
        true
    }

    pub fn target_location(&self) -> Vec3 {
        self.last.target
    }
    pub fn sentinel_location(&self) -> Vec3 {
        self.last.sentinel
    }
    pub fn traveled_distance(&self) -> f64 {
        self.distance
    }
    pub fn average_speed(&self) -> f64 {
        if self.travel_time > 0. {
            self.distance / self.travel_time
        } else {
            0.
        }
    }
    pub fn max_speed(&self) -> f64 {
        self.speed_max
    }
    pub fn min_speed(&self) -> f64 {
        self.speed_min
    }
    /// Largest filtered world-Y acceleration of the chassis origin.
    pub fn max_lateral_acceleration(&self) -> f64 {
        self.left_acc
    }
    /// Smallest filtered world-Y acceleration of the chassis origin.
    pub fn min_lateral_acceleration(&self) -> f64 {
        self.right_acc
    }

    /// One step of `step` seconds. `speed` is the chassis speed in m/s and
    /// `acceleration` the world acceleration of the chassis origin. The lateral
    /// acceleration that the statistics filter is its component along the chassis
    /// Y axis. A rejected sample leaves the driver unchanged.
    pub fn advance(
        &mut self,
        chassis: Frame,
        speed: f64,
        acceleration: Vec3,
        step: f64,
    ) -> Option<HumanOutput> {
        if !(chassis.position.is_finite()
            && chassis.rotation.is_finite()
            && chassis.rotation.norm() >= f64::MIN_POSITIVE
            && speed.is_finite()
            && acceleration.is_finite()
            && step.is_finite()
            && step > 0.)
        {
            return None;
        }
        let mut statistics = match &self.statistics {
            Some(s) => s.clone(),
            None => Statistics {
                distance: IntegralFilter::new(step, 1.)?,
                acceleration: Butterworth::new(Response::Lowpass, 4, step, 2.)?,
            },
        };
        let u = speed;
        let distance = statistics.distance.filter(u);
        // ChChassis::GetPointAcceleration gives the acceleration in chassis axes: the lateral
        // acceleration is its component along the chassis Y axis, not along world Y.
        let lateral = chassis
            .rotation
            .normalized()
            .conjugate()
            .rotate(acceleration)
            .y;
        let acc = statistics.acceleration.filter(lateral);
        if !(distance.is_finite() && acc.is_finite()) {
            return None;
        }
        let rotation = chassis.rotation.normalized();
        let n_g = project(rotation.rotate(Vec3::Y)).normalized();
        let t_g = project(rotation.rotate(Vec3::X)).normalized();

        let ut = if u > self.uthres { u } else { self.uthres };
        let factor = ut * self.preview;
        let ahead = chassis.position + rotation.rotate(Vec3::X * factor);
        let sentinel = if self.delta == 0. {
            ahead
        } else {
            let radius = (self.wheelbase + self.kug.to_radians() * ut * ut / GRAVITY) / self.delta;
            let theta = ut * self.preview / radius;
            let (s, c) = theta.sin_cos();
            let turned = Vec3::new(c * n_g.x - s * n_g.y, s * n_g.x + c * n_g.y, n_g.z);
            ahead + radius * (n_g - turned)
        };
        let (index, point, t) = self.line.locate(self.index, sentinel)?;
        let target = self.line.points[index] + self.line.unit[index] * t;
        let err = point.dot(self.line.unit[index].cross(Vec3::Z));
        let delta = if u > self.uthres {
            (self.delta + self.klat * err).clamp(-self.delta_max, self.delta_max)
        } else {
            self.delta
        };
        let steering = delta / self.delta_max;

        let d_long = self.visible_distance(index, sentinel, t_g, n_g);
        let demand = (self.klong * d_long + self.u0).min(self.umax);
        let gain = if demand < u { self.kminus } else { self.kplus };
        let tau = gain * (demand - u);
        let (throttle, brake) = if tau >= 0. {
            (tau.abs().clamp(0., 1.), 0.)
        } else {
            (0., tau.abs().clamp(0., 1.))
        };
        if ![steering, throttle, brake, target.x, sentinel.x]
            .into_iter()
            .all(f64::is_finite)
        {
            return None;
        }

        self.statistics = Some(statistics);
        self.distance = distance;
        self.travel_time += step;
        self.speed_max = self.speed_max.max(u);
        self.speed_min = self.speed_min.min(u);
        if acc > self.left_acc {
            self.left_acc = acc;
        }
        if acc < self.right_acc {
            self.right_acc = acc;
        }
        self.index = index;
        self.delta = delta;
        self.last = HumanOutput {
            inputs: DriverInputs {
                steering,
                throttle,
                brake,
                clutch: 0.,
            },
            sentinel,
            target,
        };
        Some(self.last)
    }

    fn next(&self, current: usize) -> usize {
        let n = self.left.len();
        if self.closed {
            if current + 1 < n {
                current + 1
            } else {
                0
            }
        } else if current + 2 < n {
            current + 1
        } else {
            n - 1
        }
    }

    /// Free distance ahead between the left and right road borders.
    fn visible_distance(&self, start: usize, sentinel: Vec3, t_g: Vec3, n_g: Vec3) -> f64 {
        let (mut i, mut j) = (start, start);
        let (mut i_restrict, mut j_restrict) = (false, false);
        let r_right = t_g + VIEW_ANGLE.tan() * n_g;
        let r_left = t_g - VIEW_ANGLE.tan() * n_g;
        let mut d_long = 0.;
        for _ in 0..=self.left.len() {
            if i_restrict || j_restrict {
                break;
            }
            let (i_next, j_next) = (self.next(i), self.next(j));
            let li = self.left[i] - sentinel;
            let lip = self.left[i_next] - sentinel;
            let rj = self.right[j] - sentinel;
            let rjp = self.right[j_next] - sentinel;
            let c1 = li.cross(lip).z > 0.;
            let c2 = rj.cross(rjp).z < 0.;
            let c3 = lip.cross(rjp).z > 0.;
            let c4i = li.cross(r_right).z > 0. && lip.cross(r_right).z <= 0.;
            let c4j = rj.cross(r_left).z < 0. && rjp.cross(r_left).z >= 0.;
            d_long = li.norm().max(rj.norm());
            if (c1 || c2) && c3 {
                if c1 && !c4i && !i_restrict {
                    i = i_next;
                } else {
                    d_long = li.norm();
                    i_restrict = true;
                }
                if c2 && !c4j && !j_restrict {
                    j = j_next;
                } else {
                    d_long = rj.norm();
                    j_restrict = true;
                }
            } else {
                break;
            }
        }
        d_long
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    fn straight() -> BezierCurve {
        BezierCurve::new(vec![Vec3::X * -50., Vec3::X * 150.], false).unwrap()
    }

    fn driver() -> HumanDriver {
        HumanDriver::new(straight(), 6., 0.6, 2.5).unwrap()
    }

    #[test]
    fn steers_left_toward_a_path_on_the_left_and_never_below_the_threshold_speed() {
        let mut d = driver();
        let pose = Frame::new(-Vec3::Y * 2., Quat::IDENTITY);
        // Below the engagement speed the steering angle stays zero.
        let slow = d.advance(pose, 1., Vec3::ZERO, 0.01).unwrap();
        assert_eq!(slow.inputs.steering, 0.);
        let fast = d.advance(pose, 10., Vec3::ZERO, 0.01).unwrap();
        assert!(fast.inputs.steering > 0.);
        // Pedals follow the demanded speed: u0 + Klong * distance exceeds 1 m/s.
        assert!(slow.inputs.throttle > 0. && slow.inputs.brake == 0.);
    }

    #[test]
    fn brakes_above_the_demanded_speed() {
        let mut d = driver();
        let out = d.advance(Frame::IDENTITY, 60., Vec3::ZERO, 0.01).unwrap();
        assert_eq!(out.inputs.throttle, 0.);
        assert!(out.inputs.brake > 0.);
    }

    #[test]
    fn statistics_follow_the_speed_history() {
        let mut d = driver();
        for i in 0..100 {
            let pose = Frame::new(Vec3::X * f64::from(i), Quat::IDENTITY);
            d.advance(pose, 10. + f64::from(i) * 0.01, Vec3::Y, 0.01)
                .unwrap();
        }
        assert!((d.average_speed() - d.traveled_distance() / 1.).abs() < 1e-12);
        assert_eq!(d.min_speed(), 10.);
        assert!((d.max_speed() - 10.99).abs() < 1e-12);
        assert!(d.max_lateral_acceleration() > 0. && d.min_lateral_acceleration() == 0.);
    }

    #[test]
    fn invalid_input_leaves_the_driver_unchanged() {
        let mut d = driver();
        d.advance(Frame::IDENTITY, 10., Vec3::ZERO, 0.01).unwrap();
        let mut copy = d.clone();
        assert!(d
            .advance(Frame::IDENTITY, f64::NAN, Vec3::ZERO, 0.01)
            .is_none());
        assert!(d.advance(Frame::IDENTITY, 10., Vec3::ZERO, 0.).is_none());
        let bad = Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(0., 0., 0., 0.),
        };
        assert!(d.advance(bad, 10., Vec3::ZERO, 0.01).is_none());
        assert_eq!(
            d.advance(Frame::IDENTITY, 10., Vec3::ZERO, 0.01),
            copy.advance(Frame::IDENTITY, 10., Vec3::ZERO, 0.01)
        );
        assert!(HumanDriver::new(straight(), 6., 0., 2.5).is_none());
    }

    #[test]
    fn parameters_come_from_the_json_description_and_setters_clamp() {
        let text = include_str!("../../../data/vehicle/hmmwv/driver/HumanController.json");
        let mut d = HumanDriver::from_json(text, straight(), 6., 0.6, 2.5).unwrap();
        assert_eq!((d.u0, d.umax, d.kminus), (10., 30., 0.3));
        assert!(d.set_speed_range(-5., -2.));
        assert_eq!((d.u0, d.umax), (5., 5.));
        assert!(d.set_preview_time(5.));
        assert_eq!(d.preview, 0.7);
        assert!(d.set_lateral_gains(1., 9.));
        assert_eq!((d.klat, d.kug), (0.2, 5.));
        assert!(!d.set_longitudinal_gains(f64::NAN, 0., 0.));
        assert!(
            HumanDriver::from_json("{ \"Speed Range\": 3 }", straight(), 6., 0.6, 2.5).is_none()
        );
    }

    #[test]
    fn closed_course_search_terminates() {
        let ring: Vec<Vec3> = (0..8)
            .map(|k| {
                let a = f64::from(k) * std::f64::consts::TAU / 8.;
                Vec3::new(20. * a.cos(), 20. * a.sin(), 0.)
            })
            .collect();
        let path = BezierCurve::new(ring, true).unwrap();
        let mut d = HumanDriver::new(path, 4., 0.6, 2.5).unwrap();
        let pose = Frame::new(Vec3::ZERO, Quat::IDENTITY);
        let out = d.advance(pose, 12., Vec3::ZERO, 0.01).unwrap();
        assert!(out.inputs.throttle.is_finite() && out.inputs.steering.is_finite());
    }
}
