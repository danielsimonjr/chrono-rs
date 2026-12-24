//! Built-in nonstiff ChLinkTSDA law with material points fixed in each body.
use super::{
    body::{save_vector, vector},
    check_item, fields, Body, Object, Vec3,
};
use crate::math::Wrench;
use std::collections::BTreeMap;

/// Current translational spring-damper-actuator readings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinearSpringState {
    /// Attachment distance in meters.
    pub length: f64,
    /// Current length minus rest length, in meters.
    pub deformation: f64,
    /// Rate of increase of length in m/s.
    pub speed: f64,
    /// Signed axial force in N. Positive pushes the endpoints apart.
    pub force: f64,
    /// World-space endpoints in body 1, body 2 order.
    pub points: [Vec3; 2],
}

#[derive(Clone, Copy, Debug)]
pub(super) struct LinearSpring {
    pub id: u32,
    pub ends: [usize; 2],
    local: [Vec3; 2],
    rest: f64,
    stiffness: f64,
    damping: f64,
    actuator: f64,
}

impl LinearSpring {
    pub(super) fn read(
        o: &Object,
        indices: &BTreeMap<u32, usize>,
        bodies: &[Body],
        time: f64,
    ) -> Option<Self> {
        check_item(o, time)?;
        if !fields(
            o,
            &[
                "_type",
                "_object_ID",
                "m_name",
                "m_tag",
                "ChTime",
                "visual_model",
                "cameras",
                "disabled",
                "valid",
                "broken",
                "m_body1",
                "m_body2",
                "m_loc1",
                "m_loc2",
                "m_aloc1",
                "m_aloc2",
                "m_auto_rest_length",
                "m_rest_length",
                "m_length",
                "m_length_dt",
                "m_stiff",
                "m_k",
                "m_r",
                "m_f",
            ],
        ) || o.boolean("disabled")?
            || !o.boolean("valid")?
            || o.boolean("broken")?
            || o.boolean("m_stiff")?
        {
            return None;
        }
        let endpoint = |key| indices.get(&o.object(key)?.id("_reference_ID")?).copied();
        let spring = Self {
            id: o.id("_object_ID")?,
            ends: [endpoint("m_body1")?, endpoint("m_body2")?],
            local: [vector(o.object("m_loc1")?)?, vector(o.object("m_loc2")?)?],
            rest: o.number("m_rest_length")?,
            stiffness: o.number("m_k")?,
            damping: o.number("m_r")?,
            actuator: o.number("m_f")?,
        };
        // Even when automatic, the rest length is fixed by Initialize. Never
        // rebase to the distance at a later checkpoint.
        let automatic = o.boolean("m_auto_rest_length")?;
        let state = spring.state(bodies)?;
        let close = |x: f64, y: f64| (x - y).abs() <= 1e-10 * y.abs().max(1.);
        // Initialize stores the length but leaves the rate at zero
        // until Update first evaluates the moving endpoints.
        let saved_rate = o.number("m_length_dt")?;
        if spring.ends[0] == spring.ends[1]
            || spring.stiffness < 0.
            || spring.damping < 0.
            || spring.rest < 0.
            || (automatic && time == 0. && !close(spring.rest, state.length))
            || !close(o.number("m_length")?, state.length)
            || !(close(saved_rate, state.speed) || (time == 0. && saved_rate == 0.))
        {
            return None;
        }
        for (key, point) in ["m_aloc1", "m_aloc2"].into_iter().zip(state.points) {
            if (vector(o.object(key)?)? - point).norm() > 1e-10 * point.norm().max(1.) {
                return None;
            }
        }
        Some(spring)
    }

    pub(super) fn state(&self, bodies: &[Body]) -> Option<LinearSpringState> {
        let at = |i: usize| {
            let body = &bodies[self.ends[i]];
            let arm = body.orientation.rotate(self.local[i]);
            (
                body.position + arm,
                body.velocity + body.angular_velocity.cross(arm),
            )
        };
        let (a, va) = at(0);
        let (b, vb) = at(1);
        let delta = a - b;
        let length = delta.norm_squared().sqrt();
        if !length.is_finite() || length == 0. {
            return None;
        }
        let speed = (delta / length).dot(va - vb);
        let deformation = length - self.rest;
        let force = self.actuator - self.stiffness * deformation - self.damping * speed;
        force.is_finite().then_some(LinearSpringState {
            length,
            deformation,
            speed,
            force,
            points: [a, b],
        })
    }

    pub(super) fn add(&self, bodies: &[Body], loads: &mut [Wrench]) -> Option<()> {
        let state = self.state(bodies)?;
        let [a, b] = state.points;
        let f = ((a - b) / state.length) * state.force;
        // ChLinkTSDA assembles translation in world coordinates and rotation
        // in each body's local coordinates (about its center of mass).
        for (i, (p, force)) in self.ends.into_iter().zip([(a, f), (b, -f)]) {
            let body = &bodies[i];
            let arm = p - body.position;
            loads[i].force += force;
            loads[i].torque += body.orientation.conjugate().rotate(arm.cross(force));
            if !loads[i].force.is_finite() || !loads[i].torque.is_finite() {
                return None;
            }
        }
        Some(())
    }

    pub(super) fn save(&self, o: &mut Object, bodies: &[Body]) -> Option<()> {
        let state = self.state(bodies)?;
        save_vector(o.object_mut("m_aloc1")?, state.points[0])?;
        save_vector(o.object_mut("m_aloc2")?, state.points[1])?;
        o.set_number("m_length", state.length)?;
        o.set_number("m_length_dt", state.speed)
    }
}
