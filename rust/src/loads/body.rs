//! ChLoadBodyForce, ChLoadBodyTorque and paired torques, following
//! `src/chrono/physics/ChLoadsBody.cpp`.

use super::{BodyLoad, Modulation};
use crate::{
    functions,
    math::Vec3,
    physics::{Body, System},
};
use std::{
    collections::BTreeMap,
    fmt,
    sync::{Arc, Mutex},
};

/// The function of time of `SetModulationFunction` when it is not one of the four laws of [Modulation]: any
/// [functions::ScalarFunction], a closure included. Clones share it, as the `shared_ptr` of C++.
#[derive(Clone)]
pub struct LoadFunction(Arc<Mutex<dyn functions::ScalarFunction + Send>>);

impl LoadFunction {
    /// The function of the time in s that multiplies a load.
    pub fn new(function: impl functions::ScalarFunction + Send + 'static) -> Self {
        Self(Arc::new(Mutex::new(function)))
    }

    /// `Update(time)`, then `GetVal(time)`. None for a value or a time that is not finite.
    pub fn value(&self, time: f64) -> Option<f64> {
        time.is_finite().then_some(())?;
        let mut function = self.0.lock().ok()?;
        function.update(time);
        Some(function.value(time)).filter(|v| v.is_finite())
    }
}

impl fmt::Debug for LoadFunction {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("LoadFunction")
    }
}

/// The functions that replace the modulation of a load, by load index.
pub(crate) type LoadFunctions = BTreeMap<usize, LoadFunction>;

/// The scale of load `id` at the time in s.
fn load_scale(functions: &LoadFunctions, id: usize, load: &BodyLoad, time: f64) -> Option<f64> {
    match functions.get(&id) {
        Some(function) => function.value(time),
        None => load.modulation.value(time),
    }
}

/// The scale of each load at the time in s, None for one without a finite value.
pub(super) fn load_scales(
    loads: &[BodyLoad],
    functions: &LoadFunctions,
    time: f64,
) -> Vec<Option<f64>> {
    let scale = |(id, load)| load_scale(functions, id, load, time);
    loads.iter().enumerate().map(scale).collect()
}

/// Add the loads times their scales to the forces of their free bodies.
pub(super) fn apply_scaled_loads(
    loads: &[BodyLoad],
    scales: &[Option<f64>],
    bodies: &mut [Body],
) -> Option<()> {
    let mut pairs = loads.iter().zip(scales);
    pairs.try_for_each(|(load, scale)| load.apply_scaled(bodies, (*scale)?))
}

/// Add the loads at the time in s to the forces of their free bodies.
pub(crate) fn apply_body_loads(
    loads: &[BodyLoad],
    functions: &LoadFunctions,
    bodies: &mut [Body],
    time: f64,
) -> Option<()> {
    apply_scaled_loads(loads, &load_scales(loads, functions, time), bodies)
}

impl Modulation {
    /// Scalar multiplier at the current simulation time in seconds.
    /// Sinusoidal frequencies are in Hz and phases in radians.
    pub fn value(&self, time: f64) -> Option<f64> {
        let sample = self.sample(time)?;
        sample[0].is_finite().then_some(sample[0])
    }

    /// Whether every parameter is finite.
    pub fn is_finite(&self) -> bool {
        self.pack().iter().all(|v| v.is_finite())
    }

    /// The value and its first three derivatives at the time in seconds (`ChFunction::GetVal`, `GetDer`, `GetDer2`,
    /// `GetDer3`). None for a time that is not finite.
    pub fn sample(&self, time: f64) -> Option<functions::Sample> {
        if !time.is_finite() {
            return None;
        }
        Some(match *self {
            Self::Constant(v) => functions::constant(v),
            Self::Ramp { intercept, slope } => functions::ramp(time, intercept, slope),
            Self::Sine {
                amplitude,
                frequency_hz,
                phase,
                shift,
            } => functions::sine(time, amplitude, frequency_hz, phase, shift),
            Self::SineStep {
                start,
                end,
                from,
                to,
            } => functions::sine_step(time, start, from, end, to),
        })
    }
}

impl BodyLoad {
    fn valid_geometry(&self, bodies: &[Body]) -> bool {
        let live = |id: usize| bodies.get(id).filter(|b| !b.is_removed());
        let Some(body) = live(self.body) else {
            return false;
        };
        if self.reaction.is_some_and(|id| live(id).is_none()) {
            return false;
        }
        self.vector.is_finite()
            && body.position.is_finite()
            && body.orientation.norm().is_normal()
            && self.point.is_none_or(|p| p.is_finite())
            && self
                .reaction
                .is_none_or(|id| self.point.is_none() && id != self.body && id < bodies.len())
            && self.compiled_frame.is_none_or(|q| {
                self.reaction.is_some() && q.is_finite() && (q.norm() - 1.).abs() <= 1e-12
            })
    }

    /// ChLoadBodyBodyTorque between `body_a` and `body_b` (C++ bodies A and B): the torque `torque` in N·m, scaled by
    /// `modulation`, acts on B and its opposite on A, in the axes of B when `local`, otherwise in world axes. With
    /// `compiled_quirks` the load keeps the rotation of B at this call and turns the torque as the compiled class does (see
    /// [BodyLoad::compiled_frame]). Rejects invalid bodies, the same body twice, or a non-finite torque.
    pub fn body_body_torque(
        body_a: usize,
        body_b: usize,
        torque: Vec3,
        local: bool,
        modulation: Modulation,
        compiled_quirks: bool,
        bodies: &[Body],
    ) -> Option<Self> {
        let load = Self {
            body: body_b,
            vector: torque,
            local,
            point: None,
            point_local: true,
            reaction: Some(body_a),
            modulation,
            compiled_frame: if compiled_quirks {
                Some(bodies.get(body_b)?.orientation)
            } else {
                None
            },
        };
        load.valid(bodies).then_some(load)
    }

    /// Validate the load and its body references. A paired torque can
    /// reference a fixed support on either side.
    pub fn valid(&self, bodies: &[Body]) -> bool {
        self.valid_geometry(bodies) && self.modulation.value(0.0).is_some()
    }

    /// The direction and application point have independent coordinate
    /// choices. A local torque is expressed in the primary body's frame.
    fn apply_scaled(&self, bodies: &mut [Body], scale: f64) -> Option<()> {
        if !self.valid_geometry(bodies) {
            return None;
        }
        let body = &mut bodies[self.body];
        let (force, torque) = self.wrench_at(body.position, body.frame().rotation, scale)?;
        if !body.fixed {
            if self.point.is_some() {
                body.apply_force(force);
            }
            body.apply_torque(torque);
        }
        if let Some(id) = self.reaction {
            if !bodies[id].fixed {
                bodies[id].apply_torque(-torque);
            }
        }
        Some(())
    }

    /// World force and moment on the primary body about its mass center.
    /// Used by both the multibody and potential-flow time steppers.
    pub(crate) fn wrench_at(
        &self,
        position: Vec3,
        rotation: crate::math::Quat,
        scale: f64,
    ) -> Option<(Vec3, Vec3)> {
        let direction = match self.compiled_frame {
            // R_B R_B0^T, applied to the local torque or to R_B^T times the world torque.
            Some(initial) => (rotation * initial.conjugate()).rotate(if self.local {
                self.vector
            } else {
                rotation.conjugate().rotate(self.vector)
            }),
            None if self.local => rotation.rotate(self.vector),
            None => self.vector,
        };
        let load = direction * scale;
        if !load.is_finite() {
            return None;
        }
        if let Some(point) = self.point {
            // Transform a local lever directly to avoid losing a short offset
            // when the body is far from the world origin.
            let arm = if self.point_local {
                rotation.rotate(point)
            } else {
                point - position
            };
            let torque = arm.cross(load);
            if !torque.is_finite() {
                return None;
            }
            Some((load, torque))
        } else {
            Some((Vec3::ZERO, load))
        }
    }
}

/// The accessors of a registered ChLoadBodyForce or ChLoadBodyTorque (a [BodyLoad] of [System::add_load]).
///
/// `GetForce` and `GetTorque` return the base vector times the scale of the last `Update`. A load updates at the
/// start time of each step, and `Update` returns before the scale for a fixed body (ChLoadsBody.cpp:71-73,
/// :131-133), whose scale keeps the initial 1. Here the scale is the modulation at the system time, or 1 on a fixed
/// body. The two differ only for a body fixed after it ran free, whose compiled scale stays at its last free update.
impl System {
    /// The registered load `id`, None for an unknown index.
    pub fn body_load(&self, id: usize) -> Option<&BodyLoad> {
        self.loads.get(id)
    }

    /// The [LoadFunction] of load `id`, None for one with the modulation of its [BodyLoad].
    pub fn body_load_function(&self, id: usize) -> Option<&LoadFunction> {
        self.load_functions.get(&id)
    }

    /// `SetModulationFunction` of ChLoadBodyForce, ChLoadBodyTorque and ChLoadBodyBodyTorque with one of the four laws.
    /// None, with the load unchanged, for an unknown index or a law that is not finite.
    pub fn set_body_load_modulation(&mut self, id: usize, modulation: Modulation) -> Option<()> {
        modulation.is_finite().then_some(())?;
        self.edit_body_load(id, |l| l.modulation = modulation)?;
        self.load_functions.remove(&id);
        Some(())
    }

    /// `SetModulationFunction` with any other function. It replaces the modulation of the load until the next
    /// [Self::set_body_load_modulation]. None, with the load unchanged, for an unknown index or a function without a
    /// finite value at the time of the system. A step at a time without a finite value fails and leaves the system.
    /// [Self::checkpoint] refuses a system with one: a function is code.
    pub fn set_body_load_function(&mut self, id: usize, function: LoadFunction) -> Option<()> {
        self.loads.get(id)?;
        function.value(self.time())?;
        self.load_functions.insert(id, function);
        Some(())
    }

    fn body_load_scale(&self, id: usize, load: &BodyLoad) -> Option<f64> {
        let fixed = self.bodies().get(load.body)?.fixed;
        if fixed {
            Some(1.)
        } else {
            load_scale(&self.load_functions, id, load, self.time())
        }
    }

    /// `ChLoadBodyForce::GetForce`: the base force (N) of force load `id` times its scale, in the axes in which it
    /// was given. None for an unknown index or a torque load.
    pub fn body_load_force(&self, id: usize) -> Option<Vec3> {
        let load = self.loads.get(id).filter(|l| l.point.is_some())?;
        Some(load.vector * self.body_load_scale(id, load)?)
    }

    /// `ChLoadBodyTorque::GetTorque`: the base torque (N·m) of torque load `id` times its scale. None for an unknown
    /// index or a force load.
    pub fn body_load_torque(&self, id: usize) -> Option<Vec3> {
        let load = self.loads.get(id).filter(|l| l.point.is_none())?;
        Some(load.vector * self.body_load_scale(id, load)?)
    }

    /// `ChLoadBodyForce::GetApplicationPoint`: the point (m) and whether it is in body axes. None for an unknown index
    /// or a torque load.
    pub fn body_load_application_point(&self, id: usize) -> Option<(Vec3, bool)> {
        let load = self.loads.get(id)?;
        Some((load.point?, load.point_local))
    }

    fn edit_body_load(&mut self, id: usize, edit: impl FnOnce(&mut BodyLoad)) -> Option<()> {
        let mut load = *self.loads.get(id)?;
        edit(&mut load);
        if !load.valid(self.bodies()) {
            return None;
        }
        self.loads[id] = load;
        Some(())
    }

    /// `ChLoadBodyForce::SetForce`: the base force (N) of force load `id`, in body axes when `local`, else in world
    /// axes. None, with the load unchanged, for an unknown index, a torque load or a non-finite force.
    pub fn set_body_load_force(&mut self, id: usize, force: Vec3, local: bool) -> Option<()> {
        self.loads.get(id)?.point?;
        self.edit_body_load(id, |l| (l.vector, l.local) = (force, local))
    }

    /// `ChLoadBodyForce::SetApplicationPoint`: the point (m) of force load `id`, in body axes when `local`, else in
    /// world axes. None, with the load unchanged, for an unknown index, a torque load or a non-finite point.
    pub fn set_body_load_application_point(
        &mut self,
        id: usize,
        point: Vec3,
        local: bool,
    ) -> Option<()> {
        self.loads.get(id)?.point?;
        self.edit_body_load(id, |l| (l.point, l.point_local) = (Some(point), local))
    }

    /// `ChLoadBodyTorque::SetTorque`: the base torque (N·m) of torque load `id`, in body axes when `local`, else in
    /// world axes. None, with the load unchanged, for an unknown index, a force load or a non-finite torque. A
    /// torque pair with the compiled frame keeps it.
    pub fn set_body_load_torque(&mut self, id: usize, torque: Vec3, local: bool) -> Option<()> {
        if self.loads.get(id)?.point.is_some() {
            return None;
        }
        self.edit_body_load(id, |l| (l.vector, l.local) = (torque, local))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        math::{Quat, Vec3},
        physics::System,
    };
    use std::f64::consts::FRAC_PI_2;

    /// The one decoder of the flat modulation record of the Wasm exports.
    #[test]
    fn modulation_records_unpack_by_kind() {
        let p = [1.5, -2., 0.25, 4.];
        assert_eq!(Modulation::unpack(0., p), Some(Modulation::Constant(1.5)));
        assert_eq!(
            Modulation::unpack(1., p),
            Some(Modulation::Ramp {
                intercept: 1.5,
                slope: -2.
            })
        );
        assert_eq!(
            Modulation::unpack(2., p),
            Some(Modulation::Sine {
                amplitude: 1.5,
                frequency_hz: -2.,
                phase: 0.25,
                shift: 4.
            })
        );
        assert_eq!(
            Modulation::unpack(3., p),
            Some(Modulation::SineStep {
                start: 1.5,
                end: -2.,
                from: 0.25,
                to: 4.
            })
        );
        for kind in [4., 0.5, -1., f64::NAN, f64::INFINITY] {
            assert_eq!(Modulation::unpack(kind, p), None, "{kind}");
        }
    }

    fn apply(load: &BodyLoad, bodies: &mut [Body], time: f64) -> Option<()> {
        apply_body_loads(&[*load], &LoadFunctions::new(), bodies, time)
    }

    fn load() -> BodyLoad {
        BodyLoad {
            body: 0,
            vector: Vec3::X,
            local: true,
            point: None,
            point_local: false,
            reaction: None,
            modulation: Modulation::Constant(1.),
            compiled_frame: None,
        }
    }

    fn bodies() -> [Body; 2] {
        let mut first = Body::new(2., Vec3::new(1., 2., 3.)).unwrap();
        first.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
        [first, Body::new(1., Vec3::ZERO).unwrap()]
    }

    fn advance(bodies: [Body; 2]) -> Vec<Body> {
        let mut system = System::new(Vec3::ZERO);
        for body in bodies {
            system.add_body(body);
        }
        system.step(0.25).unwrap();
        system.into_bodies()
    }

    #[test]
    fn independent_force_and_point_coordinates() {
        for local in [false, true] {
            for point_local in [false, true] {
                let mut b = bodies();
                // Apply 4 N along world Y at a 1 m lever along world X.
                let force = BodyLoad {
                    local,
                    point_local,
                    vector: if local { Vec3::X } else { Vec3::Y },
                    point: Some(if point_local {
                        -Vec3::Y
                    } else {
                        b[0].position + Vec3::X
                    }),
                    modulation: Modulation::Ramp {
                        intercept: 1.,
                        slope: 2.,
                    },
                    ..load()
                };
                apply(&force, &mut b, 1.5).unwrap();
                let result = advance(b);
                assert!((result[0].velocity - Vec3::Y * 0.5).norm() < 1e-12);
                assert!((result[0].angular_velocity - Vec3::Z).norm() < 1e-12);
            }
        }
    }

    #[test]
    fn paired_torques_use_one_world_direction() {
        let torque = BodyLoad {
            reaction: Some(1),
            ..load()
        };
        for fixed in [false, true] {
            let mut b = bodies();
            b[0].fixed = fixed;
            apply(&torque, &mut b, 0.).unwrap();
            let result = advance(b);
            let expected = if fixed { Vec3::ZERO } else { Vec3::Y * 0.25 };
            assert!((result[0].angular_velocity - expected).norm() < 1e-12);
            assert!((result[1].angular_velocity + Vec3::Y * 0.25).norm() < 1e-12);
            assert_eq!(result[1].velocity, Vec3::ZERO);
        }
    }

    #[test]
    fn registered_force_accumulates_with_pending_load_at_step_start() {
        let mut system = System::new(Vec3::ZERO);
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        body.apply_force(Vec3::Y);
        system.add_body(body);
        let force = BodyLoad {
            point: Some(Vec3::ZERO),
            point_local: true,
            modulation: Modulation::Ramp {
                intercept: 1.,
                slope: 2.,
            },
            ..load()
        };
        system.add_load(force).unwrap();
        system.step(0.5).unwrap();
        assert_eq!(system.bodies()[0].velocity, Vec3::new(0.5, 0.5, 0.));
        system.step(0.5).unwrap();
        assert_eq!(system.bodies()[0].velocity, Vec3::new(1.5, 0.5, 0.));
        assert_eq!(system.bodies()[0].angular_velocity, Vec3::ZERO);
    }

    #[test]
    fn time_laws() {
        let sine = Modulation::Sine {
            amplitude: 2.,
            frequency_hz: 0.5,
            phase: FRAC_PI_2,
            shift: 1.,
        };
        assert_eq!(sine.value(0.), Some(3.));
        assert_eq!(sine.value(1.), Some(-1.));
        let step = Modulation::SineStep {
            start: 1.,
            end: 3.,
            from: 2.,
            to: 4.,
        };
        assert_eq!(step.value(0.), Some(2.));
        assert_eq!(step.value(2.), Some(3.));
        assert_eq!(step.value(4.), Some(4.));
        assert_eq!(Modulation::Constant(1.).value(f64::NAN), None);
    }

    #[test]
    fn invalid_loads_leave_both_bodies_untouched() {
        let mut b = bodies();
        for bad in [
            BodyLoad { body: 2, ..load() },
            BodyLoad {
                reaction: Some(0),
                ..load()
            },
            BodyLoad {
                reaction: Some(2),
                ..load()
            },
            BodyLoad {
                point: Some(Vec3::ZERO),
                reaction: Some(1),
                ..load()
            },
            BodyLoad {
                modulation: Modulation::SineStep {
                    start: 1.,
                    end: 1.,
                    from: 0.,
                    to: 1.,
                },
                ..load()
            },
            BodyLoad {
                vector: Vec3::new(f64::NAN, 0., 0.),
                ..load()
            },
        ] {
            assert!(!bad.valid(&b));
            assert!(apply(&bad, &mut b, 1.).is_none());
        }
        let overflow = BodyLoad {
            vector: Vec3::X * 2.,
            modulation: Modulation::Constant(f64::MAX),
            ..load()
        };
        assert!(apply(&overflow, &mut b, 1.).is_none());
        for body in advance(b) {
            assert_eq!(body.velocity, Vec3::ZERO);
            assert_eq!(body.angular_velocity, Vec3::ZERO);
        }
    }
}
