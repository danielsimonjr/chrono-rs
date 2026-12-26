//! The two searches of `ChWheelTestRig::Initialize` for a wheel on a suspension:
//! `ComputeLoadedTravel` and `ComputeSteeringMap`, over a closure that assembles the mechanism.
use crate::functions::Interpolator;

/// Travel step and largest travel of the bracketing search and width of the final bracket, in m.
const TRAVEL_STEP: f64 = 0.01;
const MAX_TRAVEL: f64 = 0.5;
const TRAVEL_TOLERANCE: f64 = 1e-5;
/// Actuator coordinate that measures the steering ratio, and the least angle in rad that it must turn the wheel.
const PROBE: f64 = 1e-3;
const MIN_PROBE_ANGLE: f64 = 1e-9;
/// Steering angle between two points of the map, and the angle that ends a sweep, in rad.
const ANGLE_STEP: f64 = std::f64::consts::PI / 180.;
const MAX_ANGLE: f64 = 45. * ANGLE_STEP;
const MAX_STEPS: usize = 400;
/// Least growth in rad of the steering angle between two points.
const MIN_ANGLE_GAIN: f64 = 1e-6;

/// What [loaded_travel] found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoadedTravel {
    /// Displacement of the hub relative to the chassis from the design configuration, in m.
    pub travel: f64,
    /// Support force in N that the travel actuator gives there and in the design configuration.
    pub force: f64,
    pub design_force: f64,
    /// False when no travel within 0.5 m gives the load; `travel` is then the closest configuration.
    pub bracketed: bool,
    /// Number of calls of the assembly.
    pub assemblies: usize,
}

/// `ChWheelTestRig::ComputeLoadedTravel`: the suspension travel at which the travel actuator supports the hub with
/// `load` N. `assemble` moves the actuator to a travel in m, solves the static configuration and gives the actuator
/// force in N of either sign, or None when the assembly fails; its last call is at the travel returned. Steps of 1 cm
/// bracket the load, then halving finds it to 10 um. None for a load that is not finite and when the design
/// configuration cannot be assembled.
pub fn loaded_travel(
    load: f64,
    mut assemble: impl FnMut(f64) -> Option<f64>,
) -> Option<LoadedTravel> {
    if !load.is_finite() {
        return None;
    }
    let mut assemblies = 0;
    let mut eval = |travel: f64| {
        assemblies += 1;
        assemble(travel).filter(|f| f.is_finite())
    };
    let design = eval(0.)?;
    // The support of the design configuration orients the force.
    let sign = if design >= 0. { 1. } else { -1. };
    let residual = |force: f64| sign * force - load;
    let mut near = (0., residual(design));
    let mut far = near;
    let direction = if near.1 > 0. { -1. } else { 1. };
    let mut bracketed = near.1 == 0.;
    let mut k = 1.;
    while !bracketed && k * TRAVEL_STEP <= MAX_TRAVEL {
        let travel = direction * k * TRAVEL_STEP;
        let Some(force) = eval(travel) else { break };
        near = far;
        far = (travel, residual(force));
        bracketed = near.1 * far.1 <= 0.;
        k += 1.;
    }
    while bracketed && (far.0 - near.0).abs() > TRAVEL_TOLERANCE {
        let travel = 0.5 * (near.0 + far.0);
        let Some(force) = eval(travel) else { break };
        let middle = (travel, residual(force));
        if near.1 * middle.1 <= 0. {
            far = middle;
        } else {
            near = middle;
        }
    }
    let travel = if near.1.abs() < far.1.abs() {
        near.0
    } else {
        far.0
    };
    let force = eval(travel)?;
    Some(LoadedTravel {
        travel,
        force: sign * force,
        design_force: sign * design,
        bracketed,
        assemblies,
    })
}

/// The map of `ChWheelTestRig::GetSteeringMap` with its inverse.
#[derive(Clone, Debug)]
pub struct SteeringMap {
    /// Steering angle in rad over the actuator coordinate.
    pub angle: Interpolator,
    /// Actuator coordinate over the steering angle.
    pub coordinate: Interpolator,
    /// Number of calls of the assembly, the first one at the design configuration included.
    pub assemblies: usize,
}

impl SteeringMap {
    /// The compiled `SteeringFun`: the coordinate for `angle` in rad plus `offset`, within the range of the map.
    pub fn command(&self, angle: f64, offset: f64) -> f64 {
        let coordinate = self.coordinate.get_val(angle) + offset;
        let table = self.coordinate.table();
        let ends = table.first().zip(table.last());
        ends.map_or(coordinate, |(a, b)| {
            coordinate.clamp(a.1.min(b.1), a.1.max(b.1))
        })
    }
}

/// `ChWheelTestRig::ComputeSteeringMap`: the steering angle over the coordinate of the steering actuator, in steps of
/// about one degree to 45 degrees, at most 400 on each side. `assemble(coordinate, restart)` moves the actuator, from
/// the design configuration when `restart` is true and from the last one otherwise, and gives the hub yaw in rad, or
/// None when the assembly fails. A side ends where the assembly fails or the angle stops growing. None when the
/// design configuration fails or the actuator does not turn the wheel.
pub fn steering_map(mut assemble: impl FnMut(f64, bool) -> Option<f64>) -> Option<SteeringMap> {
    let mut assemblies = 1;
    let start = assemble(0., true)?;
    assemblies += 1;
    let probe = assemble(PROBE, false)? - start;
    if !probe.is_finite() || probe.abs() < MIN_PROBE_ANGLE {
        return None;
    }
    let step = ANGLE_STEP * PROBE / probe.abs();
    let mut points = vec![(0., 0.)];
    let mut slope = 0.;
    for direction in [1., -1.] {
        let mut last = 0.;
        for k in 1..=MAX_STEPS {
            let coordinate = direction * k as f64 * step;
            assemblies += 1;
            let Some(yaw) = assemble(coordinate, k == 1) else {
                break;
            };
            let angle = yaw - start;
            if !angle.is_finite() {
                break;
            }
            if slope == 0. {
                slope = if angle > 0. { 1. } else { -1. };
            }
            if (angle - last) * slope * direction < MIN_ANGLE_GAIN {
                break;
            }
            points.push((coordinate, angle));
            if angle.abs() > MAX_ANGLE {
                break;
            }
            last = angle;
        }
    }
    let inverse = points.iter().map(|&(c, a)| (a, c)).collect();
    Some(SteeringMap {
        angle: Interpolator::new(points, false)?,
        coordinate: Interpolator::new(inverse, false)?,
        assemblies,
    })
}
