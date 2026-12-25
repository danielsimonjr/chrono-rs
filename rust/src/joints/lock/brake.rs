//! ChLinkLockBrake: a free [LinkLock] with a dry friction torque about Z of marker 2, or a friction force along X.
use super::{LinkLock, LockBodyState, LockType};
use crate::{
    archive::{Reader, Writer},
    math::{Quat, Vec3},
    physics::link_mask::ConstraintMode,
};

/// `ChLinkLockBrake::Mode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BrakeMode {
    /// A torque against the relative rotation about Z.
    Rotation,
    /// A force against the relative motion along X.
    TranslateX,
}

/// ChLinkLockBrake between body 1 and body 2.
///
/// With a sticking coefficient above one the brake holds when the relative speed reaches zero or changes sign: it locks
/// the row of its degree of freedom at the present position, and frees it at the first update after the reaction
/// ([LinkLock::int_state_scatter_reactions]) exceeds the coefficient times the brake torque. The header documents this;
/// the compiled class only sets a flag, `must_stick`, that nothing reads (ChLinkLockBrake.cpp:81 and :101), so its
/// brake never holds. [LinkLock::set_compiled_quirks] gives that behaviour.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkLockBrake {
    link: LinkLock,
    torque: f64,
    sticking: f64,
    mode: BrakeMode,
    /// 0 clockwise, 1 counterclockwise: `last_dir`.
    last_dir: u8,
    must_stick: bool,
    /// Sign of the relative speed at the last update, 0 before the first one.
    speed_sign: i8,
    stuck: bool,
}

impl Default for LinkLockBrake {
    fn default() -> Self {
        Self::new()
    }
}

fn sign(v: f64) -> i8 {
    i8::from(v > 0.) - i8::from(v < 0.)
}

impl LinkLockBrake {
    /// `ChLinkLockBrake()`: no torque, sticking coefficient 1.1, rotation.
    pub fn new() -> Self {
        Self {
            link: LinkLock::with_type(LockType::Free),
            torque: 0.,
            sticking: 1.1,
            mode: BrakeMode::Rotation,
            last_dir: 0,
            must_stick: false,
            speed_sign: 0,
            stuck: false,
        }
    }

    /// The lock joint that carries the brake.
    pub fn link(&self) -> &LinkLock {
        &self.link
    }

    /// The lock joint, for `Initialize`, the reactions and the force and limit terms. Disable the brake with
    /// [Self::set_disabled].
    pub fn link_mut(&mut self) -> &mut LinkLock {
        &mut self.link
    }

    /// `GetBrakeTorque`, in N·m (N for [BrakeMode::TranslateX]).
    pub fn brake_torque(&self) -> f64 {
        self.torque
    }

    /// `SetBrakeTorque`. False, unchanged, for a value that is not finite.
    pub fn set_brake_torque(&mut self, torque: f64) -> bool {
        if torque.is_finite() {
            self.torque = torque;
        }
        torque.is_finite()
    }

    /// `GetStickingCoeff`.
    pub fn sticking_coeff(&self) -> f64 {
        self.sticking
    }

    /// `SetStickingCoeff`: the static torque over the brake torque. The brake does not stick with a value of one or
    /// less. False, unchanged, for a value that is not finite.
    pub fn set_sticking_coeff(&mut self, ratio: f64) -> bool {
        if ratio.is_finite() {
            self.sticking = ratio;
        }
        ratio.is_finite()
    }

    /// `GetBrakeMode`.
    pub fn brake_mode(&self) -> BrakeMode {
        self.mode
    }

    /// `SetBrakeMode`; a new mode frees the brake.
    pub fn set_brake_mode(&mut self, mode: BrakeMode) {
        if mode != self.mode {
            self.mode = mode;
            self.release();
        }
    }

    /// `SetDisabled`, which frees the brake.
    pub fn set_disabled(&mut self, disabled: bool) {
        self.link.set_disabled(disabled);
        self.release();
    }

    fn release(&mut self) {
        self.lock_row(0, false);
        self.lock_row(6, false);
        self.link.build_link();
        self.stuck = false;
        self.speed_sign = 0;
    }

    fn lock_row(&mut self, row: usize, on: bool) {
        if let Some(r) = self.link.mask.row_mut(row) {
            r.set_mode(if on {
                ConstraintMode::Lock
            } else {
                ConstraintMode::Free
            });
        }
    }

    /// `last_dir`: the direction of the brake torque at the last update, 0 along Z (or X), 1 against it.
    pub fn last_direction(&self) -> u8 {
        self.last_dir
    }

    /// `must_stick`: set when the direction changed with a sticking coefficient above one.
    pub fn must_stick(&self) -> bool {
        self.must_stick
    }

    /// True while the brake holds its degree of freedom.
    pub fn is_stuck(&self) -> bool {
        self.stuck
    }

    /// `Update(time)` at the body states: the lock joint, then the brake torque. None, with the brake unchanged, as
    /// [LinkLock::update].
    pub fn update(
        &mut self,
        time: f64,
        body1: &LockBodyState,
        body2: &LockBodyState,
    ) -> Option<()> {
        let mut next = self.clone();
        let sticks = !next.link.compiled_quirks
            && !next.link.disabled
            && next.torque != 0.
            && next.sticking > 1.;
        // The direction in which an overloaded brake lets go.
        let mut slip = 0;
        if next.stuck {
            // The reaction on body 2 has the direction of the load on body 1.
            let load = match next.mode {
                BrakeMode::Rotation => next.link.react_torque.z,
                BrakeMode::TranslateX => next.link.react_force.x,
            };
            if !sticks || load.abs() > next.sticking * next.torque.abs() {
                next.release();
                slip = sign(load);
            }
        }
        next.link.update(time, body1, body2)?;
        if next.link.disabled || next.torque == 0. {
            *self = next;
            return Some(());
        }
        let row = match next.mode {
            BrakeMode::Rotation => 6,
            BrakeMode::TranslateX => 0,
        };
        if !next.link.mask.row(row).is_some_and(|r| r.is_active()) {
            let speed = match next.mode {
                BrakeMode::Rotation => next.link.state.rel_wvel.z,
                BrakeMode::TranslateX => next.link.state.rel_m_dt.pos.x,
            };
            let direction = if slip != 0 { slip } else { sign(speed) };
            if sticks && slip == 0 && (direction == 0 || direction == -next.speed_sign) {
                next.stick(row);
                next.link.update(time, body1, body2)?;
            } else {
                next.brake(if slip != 0 { f64::from(slip) } else { speed });
            }
            next.speed_sign = direction;
        }
        if next.sticking <= 1. {
            next.must_stick = false;
        }
        next.link.state.is_finite().then(|| *self = next)
    }

    /// The dry friction of `UpdateForces` against `speed`. None at rest; there the compiled brake pushes along its axis,
    /// against its rule "keep torque always opposed to ang speed".
    fn brake(&mut self, speed: f64) {
        if speed == 0. && !self.link.compiled_quirks {
            return;
        }
        // C++ tests the sign of the power in rotation, but the sign of the speed alone along X.
        let against = match self.mode {
            BrakeMode::Rotation => speed * self.torque > 0.,
            BrakeMode::TranslateX if self.link.compiled_quirks => speed > 0.,
            BrakeMode::TranslateX => speed * self.torque > 0.,
        };
        let value = if against { -self.torque } else { self.torque };
        match self.mode {
            BrakeMode::Rotation => self.link.state.c_torque.z += value,
            BrakeMode::TranslateX => self.link.state.c_force.x += value,
        }
        let dir = u8::from(against);
        if dir != self.last_dir {
            self.must_stick = true;
        }
        self.last_dir = dir;
    }

    /// Lock `row` at the present relative position: marker 2 turns about its Z axis, or moves along its X axis, to
    /// where the row is zero.
    fn stick(&mut self, row: usize) {
        let rel = self.link.state.rel_m;
        let m2 = &mut self.link.marker2;
        match self.mode {
            BrakeMode::Rotation => {
                let turn = Quat::from_axis_angle(Vec3::Z, 2. * rel.rot.z.atan2(rel.rot.w));
                m2.rotation = (m2.rotation * turn).normalized();
            }
            BrakeMode::TranslateX => {
                m2.position += m2.rotation.rotate(Vec3::X * rel.pos.x);
            }
        }
        self.lock_row(row, true);
        self.link.build_link();
        self.stuck = true;
        self.must_stick = true;
    }

    /// `ArchiveOut`: the settings, the sticking state and the lock joint ([LinkLock::write_archive]).
    pub fn write_archive(&self) -> Vec<u8> {
        let mut w = Writer::new(*b"BRAK");
        let ok = (|| {
            w.f64(self.torque)?;
            w.f64(self.sticking)?;
            w.bool(self.mode == BrakeMode::TranslateX)?;
            w.bool(self.last_dir == 1)?;
            w.bool(self.must_stick)?;
            w.i64(i64::from(self.speed_sign))?;
            w.bool(self.stuck)?;
            w.bytes(&self.link.write_archive())
        })();
        debug_assert!(ok.is_some());
        w.finish()
    }

    /// `ArchiveIn`: None for a damaged record, or a stuck brake whose row is free.
    pub fn read_archive(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, *b"BRAK")?;
        let mut b = Self::new();
        let ok = b.set_brake_torque(r.f64()?) && b.set_sticking_coeff(r.f64()?);
        if r.bool()? {
            b.mode = BrakeMode::TranslateX;
        }
        b.last_dir = u8::from(r.bool()?);
        b.must_stick = r.bool()?;
        b.speed_sign = i8::try_from(r.i64()?).ok().filter(|s| s.abs() <= 1)?;
        b.stuck = r.bool()?;
        b.link = LinkLock::read_archive(r.bytes()?)?;
        let row = if b.mode == BrakeMode::Rotation { 6 } else { 0 };
        let locked = b.link.mask.row(row)?.mode() == ConstraintMode::Lock;
        (ok && r.done() && (!b.stuck || locked)).then_some(b)
    }
}
