//! Stick/slip decisions for ChShaftsClutch with a linear solver.
use super::{checkpoint::Train, Link, Shaft};

/// Persistent clutch state. A new clutch decides whether to stick from the
/// initial slip. After that, a stuck clutch can exceed its capacity for two
/// successive solves before it releases.
#[derive(Clone, Copy, Debug, Default)]
pub struct ClutchControl {
    pub(super) direction: i8,
    pub(super) overload: i8,
    pub(super) lock: Option<f64>,
    pub(super) reaction: f64,
}

impl ClutchControl {
    pub(super) fn valid(self) -> bool {
        self.reaction.is_finite()
            && match (self.direction, self.lock) {
                (0, None) => self.overload == 0 && self.reaction == 0.,
                (-1 | 1, None) => {
                    self.overload == 0 && self.reaction * f64::from(self.direction) <= 0.
                }
                (-1 | 1, Some(angle)) => angle.is_finite() && (-1..=1).contains(&self.overload),
                _ => false,
            }
    }

    // Once per step, using the incoming velocities and the previous reaction.
    // Releasing a clutch resets the overload test and updates the slip sign.
    pub(super) fn decide(&mut self, limit: f64, angle: f64, speed: f64) {
        let slipping = if limit == 0. || self.direction == 0 {
            self.direction = if speed < 0. { -1 } else { 1 };
            limit == 0. || speed != 0.
        } else if self.lock.is_none() {
            speed * f64::from(self.direction) > 0.
        } else {
            let side = if self.reaction > limit {
                1
            } else if self.reaction < -limit {
                -1
            } else {
                0
            };
            let repeated = side != 0 && self.overload == side;
            if repeated {
                self.direction = -side;
            }
            self.overload = side;
            repeated
        };
        if slipping {
            self.overload = 0;
            self.lock = None;
        } else if self.lock.is_none() {
            self.lock = Some(angle);
        }
    }
}

pub(super) fn relative(a: Shaft, b: Shaft) -> Option<(f64, f64)> {
    let speed = |s: Shaft| if s.fixed { 0. } else { s.speed };
    let angle = a.angle - b.angle;
    let slip = speed(a) - speed(b);
    (angle.is_finite() && slip.is_finite()).then_some((angle, slip))
}

/// Clutch observations. Angle (rad) and speed (rad/s) are A minus B. The
/// reaction is the signed torque on A (N·m) in the last successful step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinearClutchState {
    pub angle: f64,
    pub speed: f64,
    pub reaction: f64,
    /// Decision made at the start of the last step. A released clutch counts
    /// as slipping even when the speeds happen to match.
    pub slipping: bool,
}

impl Link {
    pub(crate) fn clutch_parts(self) -> Option<(usize, usize, f64, f64)> {
        match self {
            Self::Clutch {
                a,
                b,
                capacity,
                modulation,
            }
            | Self::ControlledClutch {
                a,
                b,
                capacity,
                modulation,
                ..
            } => Some((a, b, capacity, modulation)),
            _ => None,
        }
    }
}

impl Train {
    /// Opt into Chrono's direct-solver clutch law for this link. While sliding,
    /// the limit torque is an applied load. While stuck, the relative angle
    /// is held. The default (false) is a bounded velocity-level impulse.
    /// Changing mode resets the clutch decision history. The position error
    /// correction uses the Chrono default recovery cap of 0.6 rad/s.
    pub fn set_linear_clutch(&mut self, id: usize, enabled: bool) -> bool {
        let Some(link) = self.links.get_mut(id) else {
            return false;
        };
        let Some((a, b, capacity, modulation)) = link.clutch_parts() else {
            return false;
        };
        if matches!(link, Link::ControlledClutch { .. }) != enabled {
            *link = if enabled {
                Link::ControlledClutch {
                    a,
                    b,
                    capacity,
                    modulation,
                    control: ClutchControl::default(),
                }
            } else {
                Link::Clutch {
                    a,
                    b,
                    capacity,
                    modulation,
                }
            };
        }
        true
    }

    /// Change the requested fraction of clutch capacity, without resetting history.
    pub fn set_modulation(&mut self, id: usize, value: f64) -> bool {
        if !(0.0..=1.).contains(&value) {
            return false;
        }
        match self.links.get_mut(id) {
            Some(Link::Clutch { modulation, .. } | Link::ControlledClutch { modulation, .. }) => {
                *modulation = value;
                true
            }
            _ => false,
        }
    }

    /// Query an enabled linear clutch after its first successful step.
    pub fn linear_clutch_state(&self, id: usize) -> Option<LinearClutchState> {
        let Link::ControlledClutch { a, b, control, .. } = *self.links.get(id)? else {
            return None;
        };
        let (angle, speed) = relative(*self.shafts.get(a)?, *self.shafts.get(b)?)?;
        (control.direction != 0).then_some(LinearClutchState {
            angle,
            speed,
            reaction: control.reaction,
            slipping: control.lock.is_none(),
        })
    }
}
