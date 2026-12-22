//! Local attachment edits and velocity diagnostics for ChShaftBodyConstraint.
use super::{row::unit, Coupling, Couplings, System, Train, Vec3};

/// Chrono's GetTorqueReactionOnShaft / GetForceReactionOnShaft and the
/// corresponding body getter. Chrono uses -1 for the shaft Jacobian but
/// reports its positive multiplier. Negate both fields for the actual loads
/// on the components. Couplings::reactions already uses the physical sign.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShaftBodyReaction {
    pub shaft: f64,
    /// Local torque for rotation, local force at the anchor for translation.
    pub body: Vec3,
}

/// Instantaneous diagnostics in rad/s for rotation or m/s for translation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShaftBodyState {
    pub shaft: usize,
    pub body: usize,
    /// Unit direction in body coordinates.
    pub axis: Vec3,
    /// Local point relative to the center of mass. None for rotation.
    pub point: Option<Vec3>,
    pub shaft_speed: f64,
    /// Projection of angular velocity or anchor velocity onto the axis.
    pub body_speed: f64,
    /// Shaft minus body speed, using the current orientation. With translation
    /// this may be nonzero after a step because the row uses the incoming pose.
    pub residual: f64,
    /// Last multiplier with current axis. None before the first solve.
    pub chrono_reaction: Option<ShaftBodyReaction>,
}

impl Couplings {
    /// Change the normalized local shaft direction without repositioning
    /// either component or discarding the last solved multiplier.
    pub fn set_shaft_direction(
        &mut self,
        id: usize,
        direction: Vec3,
        world: &System,
        train: &Train,
    ) -> bool {
        let Some(direction) = unit(direction) else {
            return false;
        };
        self.edit(id, world, train, |link| {
            match link {
                Coupling::Rotation { axis, .. } | Coupling::Translation { axis, .. } => {
                    *axis = direction
                }
                Coupling::Gearbox { .. } | Coupling::Driveline(_) => return false,
            }
            true
        })
    }

    /// Change a translational shaft's local attachment point in meters.
    pub fn set_shaft_point(
        &mut self,
        id: usize,
        point: Vec3,
        world: &System,
        train: &Train,
    ) -> bool {
        self.edit(id, world, train, |link| {
            let Coupling::Translation { point: anchor, .. } = link else {
                return false;
            };
            *anchor = point;
            true
        })
    }

    /// Read a single-shaft coupling, or an inner shaft of a driveline motor at the current poses.
    /// For gearboxes use [Self::gearbox_state].
    pub fn shaft_body_state(
        &self,
        id: usize,
        world: &System,
        train: &Train,
    ) -> Option<ShaftBodyState> {
        let link = match *self.links.get(id)? {
            Coupling::Driveline(inner) => inner.resolve(world.bodies())?,
            link => link,
        };
        let (shaft, body, axis, point) = match link {
            Coupling::Rotation { shaft, body, axis } => (shaft, body, axis, None),
            Coupling::Translation {
                shaft,
                body,
                axis,
                point,
            } if point.is_finite() => (shaft, body, axis, Some(point)),
            _ => return None,
        };
        let axis = unit(axis)?;
        let rigid = world.body(body)?;
        let shaft_speed = if train.shaft_active(shaft)? {
            train.shafts[shaft].speed
        } else {
            0.
        };
        let body_speed = if rigid.fixed {
            0.
        } else {
            if !rigid.orientation.is_finite() || rigid.orientation.norm() < f64::MIN_POSITIVE {
                return None;
            }
            let velocity = point.map_or(rigid.angular_velocity, |p| rigid.point_velocity(p));
            rigid.direction_to_world(axis).dot(velocity)
        };
        let residual = shaft_speed - body_speed;
        if !residual.is_finite() {
            return None;
        }
        let chrono_reaction = if let Some(&physical) = self.reactions.get(id) {
            let body = axis * physical;
            if !body.is_finite() {
                return None;
            }
            Some(ShaftBodyReaction {
                shaft: -physical,
                body,
            })
        } else {
            None
        };
        Some(ShaftBodyState {
            shaft,
            body,
            axis,
            point,
            shaft_speed,
            body_speed,
            residual,
            chrono_reaction,
        })
    }
}
