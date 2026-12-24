//! Nonstiff ChLinkRSDA records. A spring adds a load, never a constraint row.
use super::{body::frame, check_item, fields, Body, Link, Object, Quat, Vec3};
use crate::math::Wrench;
use std::{
    collections::BTreeMap,
    f64::consts::{FRAC_PI_2, PI, TAU},
};

/// Current ChLinkRSDA readings. Rotation is body 2 relative to body 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpringState {
    /// Unwrapped angle, including the initial revolutions, in radians.
    pub angle: f64,
    /// Angle minus the spring's rest angle, in radians.
    pub deformation: f64,
    /// Relative angular speed about marker 1's Z axis, in rad/s.
    pub speed: f64,
    /// Moment acting on body 2 along that axis, in N m.
    pub torque: f64,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Spring {
    pub id: u32,
    pub ends: [usize; 2],
    local: [Quat; 2],
    stiffness: f64,
    damping: f64,
    actuator: f64,
    rest: f64,
    turns: i32,
    angle: f64,
    speed: f64,
}

pub(super) fn is_spring(record: &Object) -> bool {
    record.string("_type") == Some("ChLinkRSDA")
}

impl Spring {
    pub(super) fn read_all(
        records: &[Object],
        indices: &BTreeMap<u32, usize>,
        links: &[Link],
        bodies: &[Body],
        time: f64,
    ) -> Option<Vec<Self>> {
        let mut mounts = BTreeMap::new();
        for link in links.iter().filter(|l| !l.spherical() && !l.tilting()) {
            let z = link.frame.rotation.rotate(Vec3::Z);
            mounts.insert([link.first, link.second], z);
            mounts.insert([link.second, link.first], z);
        }
        let mut result = Vec::new();
        for o in records.iter().filter(|o| is_spring(o)) {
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
                    "m_csys1",
                    "m_csys2",
                    "m_auto_rest_angle",
                    "m_rest_angle",
                    "m_turns",
                    "m_last_angle",
                    "m_angle",
                    "m_angle_dt",
                    "m_stiff",
                    "m_k",
                    "m_r",
                    "m_t",
                ],
            ) || o.boolean("disabled")?
                || !o.boolean("valid")?
                || o.boolean("broken")?
                || o.boolean("m_stiff")?
            {
                return None;
            }
            let endpoint = |key| indices.get(&o.object(key)?.id("_reference_ID")?).copied();
            let ends = [endpoint("m_body1")?, endpoint("m_body2")?];
            let spring = Self {
                id: o.id("_object_ID")?,
                ends,
                local: [
                    frame(o.object("m_csys1")?)?.rotation,
                    frame(o.object("m_csys2")?)?.rotation,
                ],
                stiffness: o.number("m_k")?,
                damping: o.number("m_r")?,
                actuator: o.number("m_t")?,
                rest: o.number("m_rest_angle")?,
                turns: o.signed("m_turns")?,
                angle: o.number("m_angle")?,
                speed: o.number("m_angle_dt")?,
            };
            // The initial automatic rest angle is already stored by Initialize.
            o.boolean("m_auto_rest_angle")?;
            let (axis, raw, speed) = spring.measure(bodies)?;
            let diff = spring.angle - raw;
            if spring.stiffness < 0.
                || spring.damping < 0.
                || o.number("m_last_angle")? != spring.angle
                || axis.cross(*mounts.get(&ends)?).norm() > 1e-12
                || (diff - TAU * (diff / TAU).round()).abs() > 1e-10
                || (time == 0. && diff.abs() > 1e-10)
                || (spring.speed - speed).abs() > 1e-10 * speed.abs().max(1.)
                || spring.angle.abs() > TAU * 2.
            {
                return None;
            }
            spring.state()?;
            result.push(spring);
        }
        Some(result)
    }

    fn measure(&self, bodies: &[Body]) -> Option<(Vec3, f64, f64)> {
        let [first, second] = self.ends.map(|i| &bodies[i]);
        let a = first.orientation * self.local[0];
        let b = second.orientation * self.local[1];
        let axis = a.rotate(Vec3::Z);
        if (axis - b.rotate(Vec3::Z)).norm() > 1e-10 {
            return None;
        }
        let x = b.rotate(Vec3::X);
        let s = a.rotate(Vec3::Y).dot(x);
        let c = a.rotate(Vec3::X).dot(x);
        let angle = s.clamp(-1., 1.).asin();
        let raw = if c >= 0. {
            angle
        } else if s >= 0. {
            PI - angle
        } else {
            -PI - angle
        };
        let speed = axis.dot(second.angular_velocity - first.angular_velocity);
        speed.is_finite().then_some((axis, raw, speed))
    }

    pub(super) fn state(&self) -> Option<SpringState> {
        let angle = TAU * f64::from(self.turns) + self.angle;
        let deformation = angle - self.rest;
        let torque = self.actuator - self.stiffness * deformation - self.damping * self.speed;
        torque.is_finite().then_some(SpringState {
            angle,
            deformation,
            speed: self.speed,
            torque,
        })
    }

    pub(super) fn add(&self, bodies: &[Body], loads: &mut [Wrench]) -> Option<()> {
        let [a, b] = self.ends;
        let torque = (bodies[a].orientation * self.local[0]).rotate(Vec3::Z) * self.state()?.torque;
        loads[a].torque -= bodies[a].orientation.conjugate().rotate(torque);
        loads[b].torque += bodies[b].orientation.conjugate().rotate(torque);
        (loads[a].torque.is_finite() && loads[b].torque.is_finite()).then_some(())
    }

    pub(super) fn advance(&mut self, bodies: &[Body], dt: f64) -> Option<()> {
        let (_, mut angle, speed) = self.measure(bodies)?;
        if (speed * dt).abs() >= PI {
            return None;
        }
        // Preserve AdjustAngle's split between last angle and signed turns.
        // The local angle can exceed pi and is used at the next crossing.
        if self.angle > FRAC_PI_2 && angle < 0. {
            angle += TAU;
        }
        if self.angle < -FRAC_PI_2 && angle > 0. {
            angle -= TAU;
        }
        if self.angle - angle > PI {
            self.turns = self.turns.checked_add(1)?;
        }
        if self.angle - angle < -PI {
            self.turns = self.turns.checked_sub(1)?;
        }
        // Collapse the two transfer loops without iterating over a
        // potentially large archived revolution count.
        if (angle < 0. && self.turns > 0) || (angle > 0. && self.turns < 0) {
            angle += TAU * f64::from(self.turns);
            self.turns = 0;
        }
        if angle.abs() > TAU * 2. {
            return None;
        }
        self.angle = angle;
        self.speed = speed;
        self.state()?;
        Some(())
    }

    pub(super) fn save(&self, o: &mut Object) -> Option<()> {
        o.set_number("m_angle", self.angle)?;
        o.set_number("m_last_angle", self.angle)?;
        o.set_number("m_turns", f64::from(self.turns))?;
        o.set_number("m_angle_dt", self.speed)
    }
}
