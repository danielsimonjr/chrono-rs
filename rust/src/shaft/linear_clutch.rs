//! ChShaftsClutch controls and stick/slip decisions for the linear solver.
use super::{checkpoint::Train, Link, Shaft};

// Legacy links without these settings keep their original checkpoint layout.
// The forward limit is the existing capacity field on the link.
#[derive(Clone, Copy, Debug)]
pub(super) struct Settings {
    pub backward: f64,
    pub linear: bool,
    pub disabled: bool,
    pub acceleration: Option<f64>,
}

impl Settings {
    fn new(backward: f64, linear: bool) -> Self {
        Self {
            backward,
            linear,
            disabled: false,
            acceleration: None,
        }
    }
}

/// Persistent clutch state. A new clutch decides whether to stick from the
/// initial slip. After that, a stuck clutch can exceed its capacity for two
/// successive solves before it releases.
#[derive(Clone, Copy, Debug, Default)]
pub struct ClutchControl {
    pub(super) settings: Option<Settings>,
    pub(crate) direction: i8,
    pub(super) overload: i8,
    pub(crate) lock: Option<f64>,
    pub(crate) reaction: f64,
}

impl ClutchControl {
    pub(super) fn valid(self) -> bool {
        if let Some(settings) = self.settings {
            if !settings.backward.is_finite()
                || settings.backward > 0.
                || !settings.acceleration.is_none_or(f64::is_finite)
                || (!settings.linear && self.direction != 0)
            {
                return false;
            }
        }
        self.reaction.is_finite()
            && match (self.direction, self.lock) {
                (0, None) => self.overload == 0 && (self.settings.is_some() || self.reaction == 0.),
                (-1 | 1, None) => {
                    self.overload == 0 && self.reaction * f64::from(self.direction) <= 0.
                }
                (-1 | 1, Some(angle)) => angle.is_finite() && (-1..=1).contains(&self.overload),
                _ => false,
            }
    }

    pub(super) fn reset_decision(&mut self) {
        self.direction = 0;
        self.overload = 0;
        self.lock = None;
    }

    // Once per step, using the incoming velocities and the previous reaction.
    // Releasing a clutch resets the overload test and updates the slip sign.
    pub(crate) fn decide(&mut self, [low, high]: [f64; 2], angle: f64, speed: f64) {
        let released = low == 0. && high == 0.;
        let slipping = if released || self.direction == 0 {
            self.direction = if speed < 0. { -1 } else { 1 };
            released || speed != 0.
        } else if self.lock.is_none() {
            speed * f64::from(self.direction) > 0.
        } else {
            let side = if self.reaction > high {
                1
            } else if self.reaction < low {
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
    // A fixed shaft keeps the speed it was given, which ChShaftsCouple::GetRelativePosDt reads.
    let angle = a.angle - b.angle;
    let slip = a.speed - b.speed;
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

/// Settings and measurements of an individual shaft clutch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClutchState {
    /// Unmodulated backward and forward limits in N·m. Chrono's single
    /// GetTorqueLimit getter corresponds to the forward value.
    pub limits: [f64; 2],
    pub modulation: f64,
    pub disabled: bool,
    /// Whether this link uses direct-solver stick/slip decisions.
    pub linear: bool,
    /// Always false for the bounded-impulse mode, even with relative motion.
    pub slipping: bool,
    /// Angle (rad) and speed (rad/s) of shaft A minus shaft B.
    pub angle: f64,
    pub speed: f64,
    /// Relative acceleration (rad/s²) after a step with extended controls.
    /// Legacy links and links without a completed step have no sample.
    pub acceleration: Option<f64>,
    /// Chrono's cached reactions on A and B (N·m). These retain the last
    /// reading while disabled. Use Train::reactions for transmitted torques.
    pub reactions: [f64; 2],
}

impl ClutchState {
    /// Chrono's nominal bilateral row count for model statistics.
    /// Disabled and sliding links can contribute no active equation.
    pub const BILATERAL_CONSTRAINTS: usize = 1;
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
    /// Install a ChShaftsClutch with default symmetric 1 N·m limits,
    /// full modulation, and bounded impulses. IDs refer to this train.
    pub fn add_controlled_clutch(&mut self, a: usize, b: usize) -> Option<usize> {
        if a == b || a >= self.shafts.len() || b >= self.shafts.len() {
            return None;
        }
        let id = self.links.len();
        self.links.try_reserve(1).ok()?;
        self.links.push(Link::ControlledClutch {
            a,
            b,
            capacity: 1.,
            modulation: 1.,
            control: ClutchControl {
                settings: Some(Settings::new(-1., false)),
                ..Default::default()
            },
        });
        Some(id)
    }

    fn settings_mut(&mut self, id: usize) -> Option<(&mut f64, &mut Settings)> {
        let link = self.links.get_mut(id)?;
        if let Link::Clutch {
            a,
            b,
            capacity,
            modulation,
        } = *link
        {
            *link = Link::ControlledClutch {
                a,
                b,
                capacity,
                modulation,
                control: ClutchControl {
                    settings: Some(Settings::new(-capacity, false)),
                    reaction: self.reactions.get(id).copied().unwrap_or_default(),
                    ..Default::default()
                },
            };
        }
        let Link::ControlledClutch {
            capacity, control, ..
        } = link
        else {
            return None;
        };
        let settings = control
            .settings
            .get_or_insert_with(|| Settings::new(-*capacity, true));
        Some((capacity, settings))
    }

    /// Set equal limits in both directions using the magnitude of the argument.
    pub fn set_clutch_torque_limit(&mut self, id: usize, limit: f64) -> bool {
        self.set_clutch_torque_limits(id, -limit.abs(), limit.abs())
    }

    /// Set asymmetric torque limits in N·m. Both must be finite and their
    /// closed interval must contain zero. Either side may be zero.
    pub fn set_clutch_torque_limits(&mut self, id: usize, low: f64, high: f64) -> bool {
        if !low.is_finite() || !high.is_finite() || low > 0. || high < 0. {
            return false;
        }
        let Some((capacity, settings)) = self.settings_mut(id) else {
            return false;
        };
        *capacity = high;
        settings.backward = low;
        true
    }

    /// Disable torque transfer without changing the limits or modulation.
    pub fn set_clutch_disabled(&mut self, id: usize, disabled: bool) -> bool {
        let Some((_, settings)) = self.settings_mut(id) else {
            return false;
        };
        settings.disabled = disabled;
        true
    }

    /// Match ChShaftsClutch::SetModulation by clamping a finite pedal
    /// command to `[0,1]`. The strict [Self::set_modulation] also remains available.
    pub fn set_clutch_modulation(&mut self, id: usize, value: f64) -> bool {
        value.is_finite() && self.set_modulation(id, value.clamp(0., 1.))
    }

    /// Read configuration, A minus B kinematics and cached signed reactions.
    pub fn clutch_state(&self, id: usize) -> Option<ClutchState> {
        let link = *self.links.get(id)?;
        let (a, b, capacity, modulation) = link.clutch_parts()?;
        if a == b || !capacity.is_finite() || capacity < 0. || !(0.0..=1.).contains(&modulation) {
            return None;
        }
        let (angle, speed) = relative(*self.shafts.get(a)?, *self.shafts.get(b)?)?;
        let (settings, slipping, reaction) = if let Link::ControlledClutch { control, .. } = link {
            if !control.valid() {
                return None;
            }
            (
                control
                    .settings
                    .unwrap_or_else(|| Settings::new(-capacity, true)),
                control.direction != 0 && control.lock.is_none(),
                control.reaction,
            )
        } else {
            (
                Settings::new(-capacity, false),
                false,
                self.reactions.get(id).copied().unwrap_or_default(),
            )
        };
        reaction.is_finite().then_some(ClutchState {
            limits: [settings.backward, capacity],
            modulation,
            disabled: settings.disabled,
            linear: settings.linear,
            slipping,
            angle,
            speed,
            acceleration: settings.acceleration,
            reactions: [reaction, -reaction],
        })
    }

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
        if let Link::ControlledClutch { control, .. } = link {
            if let Some(settings) = &mut control.settings {
                if settings.linear != enabled {
                    settings.linear = enabled;
                    control.reset_decision();
                }
                return true;
            }
        }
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
