// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The gear state machine of `ChTransmission`, `ChAutomaticTransmission` and
//! `ChManualTransmission` (`src/chrono_vehicle/ChTransmission.cpp`).
//!
//! Gear -1 is reverse, 0 neutral and 1 to `max_gear` the forward gears. A
//! gear ratio is the driveshaft speed over the motorshaft speed: negative in
//! reverse and `NEUTRAL_GEAR_RATIO` in neutral.
//!
//! `SetGear` asserts `-1 <= gear <= max gear`. Without the assertions the
//! compiled class stores any gear: one above the maximum gets the neutral
//! ratio and one below -1 the reverse ratio. [GearBox::set_gear] rejects them
//! and keeps the state.

use crate::powertrain::DriveMode;

/// `CHRONO_NEUTRAL_GEAR_RATIO`.
pub const NEUTRAL_GEAR_RATIO: f64 = 1e20;

/// Largest number of forward gears.
pub const MAX_FORWARD_GEARS: usize = 255;

/// `ChTransmission::Type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TransmissionKind {
    Automatic,
    Manual,
}

/// `ChAutomaticTransmission::ShiftMode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShiftMode {
    /// The derived transmission selects the gear (the default).
    Automatic,
    /// Manumatic: `ShiftUp` and `ShiftDown` change the gear in forward drive.
    Manual,
}

/// The callback a gear change triggers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShiftEvent {
    /// The gear did not change; no callback.
    Unchanged,
    /// `OnGearShift`: a forward or the reverse gear was selected.
    Gear,
    /// `OnNeutralShift`: neutral was selected.
    Neutral,
}

/// The gear ratios, the current gear and, for an automatic transmission, the
/// drive and shift modes.
#[derive(Clone, Debug, PartialEq)]
pub struct GearBox {
    kind: TransmissionKind,
    /// `m_gear_ratios`: the reverse ratio, then the forward ratios.
    ratios: Vec<f64>,
    gear: i32,
    ratio: f64,
    drive_mode: DriveMode,
    shift_mode: ShiftMode,
}

impl GearBox {
    /// `ChTransmission::Initialize`: store the ratios of `SetGearRatios` and
    /// select first gear. A positive reverse ratio is negated. Returns `None`
    /// for no or more than [MAX_FORWARD_GEARS] forward gears or a non-finite
    /// ratio. An automatic transmission starts in forward drive with
    /// automatic shifting.
    pub fn new(kind: TransmissionKind, forward: &[f64], reverse: f64) -> Option<Self> {
        if forward.is_empty()
            || forward.len() > MAX_FORWARD_GEARS
            || !reverse.is_finite()
            || !forward.iter().all(|r| r.is_finite())
        {
            return None;
        }
        let mut ratios = Vec::with_capacity(forward.len() + 1);
        ratios.push(if reverse > 0. { -reverse } else { reverse });
        ratios.extend_from_slice(forward);
        // The constructor state: gear -1 with the neutral ratio.
        let mut gearbox = Self {
            kind,
            ratios,
            gear: -1,
            ratio: NEUTRAL_GEAR_RATIO,
            drive_mode: DriveMode::Forward,
            shift_mode: ShiftMode::Automatic,
        };
        gearbox.set_gear(1)?;
        Some(gearbox)
    }

    pub fn kind(&self) -> TransmissionKind {
        self.kind
    }

    /// `GetCurrentGear`.
    pub fn gear(&self) -> i32 {
        self.gear
    }

    /// `m_current_gear_ratio`.
    pub fn ratio(&self) -> f64 {
        self.ratio
    }

    /// `GetMaxGear`: the number of forward gears.
    pub fn max_gear(&self) -> i32 {
        (self.ratios.len() - 1) as i32
    }

    /// The reverse ratio (negative or zero), then the forward ratios.
    pub fn ratios(&self) -> &[f64] {
        &self.ratios
    }

    /// `GetDriveMode`; `None` for a manual transmission.
    pub fn drive_mode(&self) -> Option<DriveMode> {
        (self.kind == TransmissionKind::Automatic).then_some(self.drive_mode)
    }

    /// `GetShiftMode`; `None` for a manual transmission.
    pub fn shift_mode(&self) -> Option<ShiftMode> {
        (self.kind == TransmissionKind::Automatic).then_some(self.shift_mode)
    }

    /// `ChTransmission::SetGear`. Selecting the current gear triggers no
    /// callback. The drive mode of an automatic transmission is not changed.
    /// Returns `None` and keeps the state for a gear outside `-1..=max_gear`.
    pub fn set_gear(&mut self, gear: i32) -> Option<ShiftEvent> {
        if gear < -1 || gear > self.max_gear() {
            return None;
        }
        if gear == self.gear {
            return Some(ShiftEvent::Unchanged);
        }
        self.gear = gear;
        Some(match usize::try_from(gear) {
            Err(_) => {
                self.ratio = self.ratios[0];
                ShiftEvent::Gear
            }
            Ok(0) => {
                self.ratio = NEUTRAL_GEAR_RATIO;
                ShiftEvent::Neutral
            }
            Ok(i) => {
                self.ratio = self.ratios[i];
                ShiftEvent::Gear
            }
        })
    }

    /// `ShiftUp`. Automatic: one gear up only with manual shifting in forward
    /// drive. Manual: one gear up from reverse through neutral to the top gear.
    pub fn shift_up(&mut self) -> ShiftEvent {
        let allowed = match self.kind {
            TransmissionKind::Automatic => {
                self.shift_mode == ShiftMode::Manual && self.drive_mode == DriveMode::Forward
            }
            TransmissionKind::Manual => true,
        };
        if allowed && self.gear < self.max_gear() {
            self.set_gear(self.gear + 1)
                .unwrap_or(ShiftEvent::Unchanged)
        } else {
            ShiftEvent::Unchanged
        }
    }

    /// `ShiftDown`. Automatic: one gear down to first only with manual
    /// shifting in forward drive. Manual: one gear down through neutral to
    /// reverse.
    pub fn shift_down(&mut self) -> ShiftEvent {
        let lowest = match self.kind {
            TransmissionKind::Automatic
                if self.shift_mode == ShiftMode::Manual
                    && self.drive_mode == DriveMode::Forward =>
            {
                1
            }
            TransmissionKind::Automatic => return ShiftEvent::Unchanged,
            TransmissionKind::Manual => -1,
        };
        if self.gear > lowest {
            self.set_gear(self.gear - 1)
                .unwrap_or(ShiftEvent::Unchanged)
        } else {
            ShiftEvent::Unchanged
        }
    }

    /// `ChAutomaticTransmission::SetDriveMode`: forward selects first gear,
    /// neutral gear 0 and reverse gear -1. Selecting the current mode changes
    /// nothing, even after a direct [Self::set_gear]. `None` for a manual
    /// transmission.
    pub fn set_drive_mode(&mut self, mode: DriveMode) -> Option<ShiftEvent> {
        if self.kind != TransmissionKind::Automatic {
            return None;
        }
        if mode == self.drive_mode {
            return Some(ShiftEvent::Unchanged);
        }
        self.drive_mode = mode;
        self.set_gear(match mode {
            DriveMode::Forward => 1,
            DriveMode::Neutral => 0,
            DriveMode::Reverse => -1,
        })
    }

    /// `ChAutomaticTransmission::SetShiftMode`. `false` for a manual transmission.
    pub fn set_shift_mode(&mut self, mode: ShiftMode) -> bool {
        if self.kind != TransmissionKind::Automatic {
            return false;
        }
        self.shift_mode = mode;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn manual_reaches_reverse_and_rejects_out_of_range() {
        let mut g = GearBox::new(TransmissionKind::Manual, &[0.3, 0.6], 0.2).unwrap();
        assert_eq!(g.ratios(), &[-0.2, 0.3, 0.6]);
        assert_eq!((g.gear(), g.ratio()), (1, 0.3));
        assert_eq!(g.shift_down(), ShiftEvent::Neutral);
        assert_eq!(g.shift_down(), ShiftEvent::Gear);
        assert_eq!((g.gear(), g.ratio()), (-1, -0.2));
        assert_eq!(g.shift_down(), ShiftEvent::Unchanged);
        let before = g.clone();
        assert!(g.set_gear(3).is_none());
        assert!(g.set_gear(-2).is_none());
        assert_eq!(g, before);
        assert!(g.set_drive_mode(DriveMode::Neutral).is_none());
        assert!(!g.set_shift_mode(ShiftMode::Manual));
        assert_eq!(g, before);
        assert!(GearBox::new(TransmissionKind::Manual, &[], -1.).is_none());
        assert!(GearBox::new(TransmissionKind::Manual, &[f64::NAN], -1.).is_none());
    }
}
