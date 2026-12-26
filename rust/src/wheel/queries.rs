// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Queries and settings of a mounted wheel and its tire: the step size,
//! force report, internal states and checkpoint text of `ChTire` and
//! `ChForceElementTire`, `ChWheel::Synchronize` with a supplied force and the
//! contact mesh of `ChRigidTire`.
use super::{contact_rotation, lag_loads, Tire};
use crate::{
    math::{Frame, Vec3},
    physics::System,
    vehicle_cosim::TerrainForce,
};

/// `ChForceElementTire::ReportTireForceLocal` with the contact data of the
/// tire. Without contact every load is zero and there is no frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TireReport {
    /// Contact frame in world coordinates: X along the tire heading, Z along
    /// the terrain normal. For a cambered wheel the rotation of a single-point
    /// contact is not a unit quaternion, as in C++.
    pub frame: Option<Frame>,
    /// Force in N and moment in N·m at the contact point, in contact axes.
    pub force: Vec3,
    pub moment: Vec3,
    /// `ContactData::normal_force` in N.
    pub normal_force: f64,
    /// `GetDeflection` in m.
    pub deflection: f64,
    /// `GetTireOmega` in rad/s, zero without contact.
    pub omega: f64,
    /// `GetLongitudinalGripSaturation` and `GetLateralGripSaturation` of a
    /// Pac02 tire, zero for the other models and without load.
    pub grip_saturation: [f64; 2],
}

impl System {
    /// `ChWheel::GetSpindle`: the body that carries a wheel.
    pub fn wheel_spindle(&self, id: usize) -> Option<usize> {
        Some(self.wheels.get(id)?.spindle)
    }

    /// `ChTire::GetTemplateName` of the fitted tire. Some(None) for a bare
    /// rim, None for an invalid handle.
    pub fn tire_template(&self, id: usize) -> Option<Option<&'static str>> {
        Some(self.wheels.get(id)?.tire.as_ref().map(|t| match t {
            Tire::Fiala(..) => "FialaTire",
            Tire::TMeasy(..) => "TMeasyTire",
            Tire::Handling(model, _) => model.template(),
            Tire::Rigid(_) => "RigidTire",
        }))
    }

    /// `ChTire::GetRadius` in m: the unloaded radius of a Fiala or rigid tire
    /// and the effective rolling radius of the last step of the others. None
    /// for a bare rim and an invalid handle.
    pub fn tire_radius(&self, id: usize) -> Option<f64> {
        Some(match self.wheels.get(id)?.tire.as_ref()? {
            Tire::Fiala(tire, _) => tire.radius,
            Tire::Rigid(tire) => tire.radius,
            Tire::TMeasy(_, state) | Tire::Handling(_, state) => state.radius,
        })
    }

    /// `ChTire::SetStepsize`: the interval in s over which the bristle states
    /// advance in each system step. None, the default here, takes the step
    /// of the system; ChTire starts with 1 ms whatever the system step is,
    /// although its bristle model needs the system step
    /// (`ChTMeasyTire.cpp:285`). Fiala and rigid tires have no such state and
    /// ignore the value. Returns false and changes nothing for a bare rim, an
    /// invalid handle or an interval that is not positive and finite.
    pub fn set_tire_step(&mut self, id: usize, step: Option<f64>) -> bool {
        let valid = step.is_none_or(|h| h > 0. && h.is_finite());
        match self.wheels.get_mut(id) {
            Some(wheel) if valid && wheel.tire.is_some() => {
                wheel.step = step;
                true
            }
            _ => false,
        }
    }

    /// `ChTire::GetStepsize`: Some(None) follows the system step.
    pub fn tire_step(&self, id: usize) -> Option<Option<f64>> {
        let wheel = self.wheels.get(id)?;
        wheel.tire.as_ref().map(|_| wheel.step)
    }

    /// `ChWheel::Synchronize(tire_force)`: apply a force and moment in world
    /// axes at `force.point` to the spindle during the next step, beside the
    /// load of a fitted tire. A cosimulation uses it on a bare rim. Returns
    /// None, with the spindle unchanged, for an invalid handle or a value
    /// that is not finite.
    pub fn apply_tire_force(&mut self, id: usize, force: TerrainForce) -> Option<()> {
        let spindle = self.wheels.get(id)?.spindle;
        if ![force.point, force.force, force.moment]
            .iter()
            .all(|v| v.is_finite())
        {
            return None;
        }
        let mut body = self.body(spindle)?.clone();
        body.apply_force_at(force.force, force.point);
        body.apply_torque(force.moment);
        body.validate().ok()?;
        let target = self.body_mut(spindle)?;
        target.apply_force_at(force.force, force.point);
        target.apply_torque(force.moment);
        Some(())
    }

    /// `ReportTireForceLocal` of a force-element tire at the present state,
    /// without the force lag. None for a bare rim, a rigid tire (the C++
    /// function throws) and an invalid handle.
    pub fn tire_report(&self, id: usize) -> Option<TireReport> {
        let wheel = self.wheels.get(id)?;
        let tire = wheel.tire.as_ref()?;
        if matches!(tire, Tire::Rigid(_)) {
            return None;
        }
        let (state, patch) = wheel.probe(self.bodies(), &self.wheel_terrain)?;
        let Some(patch) = patch else {
            return Some(TireReport::default());
        };
        let axle = state.orientation.rotate(Vec3::Y);
        let axes = super::contact_axes(axle, patch, wheel.method);
        let mut plain = wheel.clone();
        if let Some(Tire::Fiala(_, old) | Tire::TMeasy(_, old) | Tire::Handling(_, old)) =
            &mut plain.tire
        {
            old.lagged = None;
        }
        let (load, _) = plain.sample(self.bodies(), &self.wheel_terrain, 0.)?;
        let arm = patch.point - state.position;
        let ([force, moment], _) =
            lag_loads(axes, arm, (load.force, load.moment), [Vec3::ZERO; 2])?;
        let grip_saturation = match tire {
            Tire::Handling(model, old) => {
                model.kinematics(&state, patch, axes, old)?.grip_saturation
            }
            _ => [0.; 2],
        };
        Some(TireReport {
            frame: Some(Frame {
                position: patch.point,
                rotation: contact_rotation(axle, patch, wheel.method),
            }),
            force,
            moment,
            normal_force: force.z,
            deflection: patch.depth,
            omega: state.omega,
            grip_saturation,
        })
    }

    /// `ChForceElementTire::GetInternalStates`: the longitudinal and lateral
    /// bristle deflections in m. Zero for a Fiala tire, which has none; None
    /// for a bare rim, a rigid tire and an invalid handle.
    pub fn tire_states(&self, id: usize) -> Option<[f64; 2]> {
        match self.wheels.get(id)?.tire.as_ref()? {
            Tire::Fiala(..) => Some([0.; 2]),
            Tire::TMeasy(_, old) | Tire::Handling(_, old) => Some(old.bristles),
            Tire::Rigid(_) => None,
        }
    }

    /// `ChForceElementTire::SetInternalStates`. A Fiala tire accepts and
    /// ignores the values. None, with the tire unchanged, where
    /// [Self::tire_states] is None or for a value that is not finite.
    pub fn set_tire_states(&mut self, id: usize, states: [f64; 2]) -> Option<()> {
        if !states.iter().all(|v| v.is_finite()) {
            return None;
        }
        match self.wheels.get_mut(id)?.tire.as_mut()? {
            Tire::Fiala(..) => {}
            Tire::TMeasy(_, old) | Tire::Handling(_, old) => old.bristles = states,
            Tire::Rigid(_) => return None,
        }
        Some(())
    }

    /// `ChForceElementTire::WriteCheckpoint` in ASCII: the two internal
    /// states on one line. They are written with all their digits; the C++
    /// file keeps six (`ChForceElementTire.cpp:96`), which `compiled_quirks`
    /// reproduces.
    pub fn tire_checkpoint(&self, id: usize, compiled_quirks: bool) -> Option<String> {
        let [x, y] = self.tire_states(id)?;
        Some(if compiled_quirks {
            let digits = crate::cxx_text::stream;
            format!("{} {}\n", digits(x), digits(y))
        } else {
            format!("{x:e} {y:e}\n")
        })
    }

    /// `ChForceElementTire::ReadCheckpoint`: the first line of the text must
    /// start with two numbers. None, with the tire unchanged, otherwise.
    pub fn read_tire_checkpoint(&mut self, id: usize, text: &str) -> Option<()> {
        let mut numbers = text.lines().next()?.split_ascii_whitespace();
        let mut next = || numbers.next()?.parse::<f64>().ok();
        let states = [next()?, next()?];
        self.set_tire_states(id, states)
    }

    /// `ChRigidTire::Synchronize`: longitudinal slip, slip angle and camber
    /// angle (rad) of a rigid tire as a disc of its radius on the wheel
    /// terrain. The contact solver does not use them. Zeros without contact;
    /// None for another tire.
    pub fn rigid_tire_slip(&self, id: usize) -> Option<[f64; 3]> {
        let wheel = self.wheels.get(id)?;
        let Some(Tire::Rigid(tire)) = &wheel.tire else {
            return None;
        };
        let (state, _) = wheel.probe(self.bodies(), &self.wheel_terrain)?;
        let axle = state.orientation.rotate(Vec3::Y);
        let hit = wheel
            .road
            .as_ref()
            .unwrap_or(&self.wheel_terrain)
            .disc_contact(state.position, axle, tire.radius, tire.width, wheel.method)
            .ok()?;
        let Some(hit) = hit else {
            return Some([0.; 3]);
        };
        let (slip, _) = super::reported_slip(&state, hit, wheel.method, tire.radius);
        slip.iter().all(|v| v.is_finite()).then_some(slip)
    }

    /// `ChRigidTire::GetMeshVertexStates`: world positions (m) and velocities
    /// (m/s) of the vertices of the contact mesh, in file order. None for
    /// another tire or a cylinder contact.
    pub fn rigid_tire_vertices(&self, id: usize) -> Option<Vec<[Vec3; 2]>> {
        let wheel = self.wheels.get(id)?;
        if !matches!(wheel.tire, Some(Tire::Rigid(_))) {
            return None;
        }
        let body = self.body(wheel.spindle)?;
        let frame = body.collision_frame();
        let state = |&v: &Vec3| {
            let p = frame.transform_point(v);
            [p, body.velocity_at(p)]
        };
        Some(body.mesh.as_ref()?.vertices().iter().map(state).collect())
    }
}
