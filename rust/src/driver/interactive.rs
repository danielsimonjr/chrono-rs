//! `ChInteractiveDriver`: keyboard control of a vehicle, independent of a
//! keyboard event handler.
//!
//! Key presses move a target for each input (steering in [-1, 1], throttle,
//! braking and clutch in [0, 1]); `advance` moves each input toward its target
//! with first-order dynamics, `input' = gain (target - input)`, integrated by
//! explicit Euler sub-steps of at most the internal step size, and clamps it to
//! its range as `ChDriver::SetSteering` and the other setters do. In the
//! cumulative keyboard mode each press nudges a target by a fixed increment; in
//! the held mode the targets follow the keys that are down. In the joystick and
//! lock modes `advance` changes nothing. No joystick is available, so the
//! joystick mode is never entered, as in the base class of Chrono.
//!
//! Differences from Chrono: an internal step size that is not positive is
//! rejected (Chrono loops forever in `Advance`), and one `advance` call takes at
//! most [InteractiveDriver::MAX_SUBSTEPS] sub-steps.
use super::DriverInputs;

/// `ChInteractiveDriver::InputMode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InputMode {
    /// Inputs locked at their current values.
    Lock,
    /// Keyboard control (default).
    Keyboard,
    /// Joystick control; never entered without a joystick.
    Joystick,
}

/// `ChInteractiveDriver::KeyboardMode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KeyboardMode {
    /// Each key press nudges a target by a fixed increment (default).
    Cumulative,
    /// The targets follow the keys held down.
    Held,
}

/// `ChInteractiveDriver::InputKey`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InputKey {
    Throttle,
    Brake,
    SteerLeft,
    SteerRight,
    Clutch,
}

/// `ChInteractiveDriver`.
#[derive(Clone, Debug, PartialEq)]
pub struct InteractiveDriver {
    mode: InputMode,
    keyboard: KeyboardMode,
    keyboard_set: bool,
    keys: [bool; 5],
    /// Targets: steering, throttle, braking, clutch.
    target: [f64; 4],
    /// Increments per key press: steering, throttle, braking, clutch.
    delta: [f64; 4],
    /// Gains in 1/s: steering, throttle, braking, clutch.
    gain: [f64; 4],
    step: f64,
    inputs: DriverInputs,
}

impl Default for InteractiveDriver {
    fn default() -> Self {
        Self::new()
    }
}

/// `ChClamp` with constant bounds: `f64::clamp` passes a NaN and keeps the sign of
/// zero, as Chrono does.
fn clamp(value: f64, min: f64, max: f64) -> f64 {
    value.clamp(min, max)
}

const STEERING: usize = 0;
const THROTTLE: usize = 1;
const BRAKING: usize = 2;
const CLUTCH: usize = 3;

impl InteractiveDriver {
    /// The largest number of sub-steps of one [Self::advance] call.
    pub const MAX_SUBSTEPS: f64 = (1 << 24) as f64;

    /// The defaults of Chrono: keyboard input in the cumulative mode, increments
    /// 1/50, gains 4 1/s, internal step 1e-3 s, all inputs and targets zero.
    pub fn new() -> Self {
        Self {
            mode: InputMode::Keyboard,
            keyboard: KeyboardMode::Cumulative,
            keyboard_set: false,
            keys: [false; 5],
            target: [0.; 4],
            delta: [1. / 50.; 4],
            gain: [4.; 4],
            step: 1e-3,
            inputs: DriverInputs::default(),
        }
    }

    /// The current inputs (`GetInputs`).
    pub fn inputs(&self) -> DriverInputs {
        self.inputs
    }

    /// The targets: steering, throttle, braking and clutch.
    pub fn targets(&self) -> [f64; 4] {
        self.target
    }

    /// `HasJoystick`: always false.
    pub fn has_joystick(&self) -> bool {
        false
    }

    /// `GetInputMode`.
    pub fn input_mode(&self) -> InputMode {
        self.mode
    }

    /// `SetInputMode`. The keyboard mode releases the keys and zeroes the targets;
    /// the joystick mode is refused without a joystick, with the state unchanged
    /// (Chrono prints a message); the lock mode freezes the inputs.
    pub fn set_input_mode(&mut self, mode: InputMode) {
        match mode {
            InputMode::Keyboard => {
                self.keys = [false; 5];
                self.target = [0.; 4];
                self.mode = mode;
            }
            InputMode::Joystick => {
                if self.has_joystick() {
                    self.mode = mode;
                }
            }
            InputMode::Lock => self.mode = mode,
        }
    }

    /// `GetKeyboardMode`.
    pub fn keyboard_mode(&self) -> KeyboardMode {
        self.keyboard
    }

    /// `SetKeyboardMode`: records that the application chose a mode; a change of
    /// mode releases the keys and zeroes the targets.
    pub fn set_keyboard_mode(&mut self, mode: KeyboardMode) {
        self.keyboard_set = true;
        if mode == self.keyboard {
            return;
        }
        self.keys = [false; 5];
        self.target = [0.; 4];
        self.keyboard = mode;
    }

    /// `SetDefaultKeyboardMode`: the mode of a visual system, ignored once the
    /// application has called [Self::set_keyboard_mode].
    pub fn set_default_keyboard_mode(&mut self, mode: KeyboardMode) {
        if self.keyboard_set {
            return;
        }
        self.set_keyboard_mode(mode);
        self.keyboard_set = false;
    }

    /// `SetKeyState`: whether a key is held down (used in the held mode).
    pub fn set_key_state(&mut self, key: InputKey, pressed: bool) {
        self.keys[key as usize] = pressed;
    }

    /// `ReleaseAllKeys`.
    pub fn release_all_keys(&mut self) {
        self.keys = [false; 5];
    }

    /// `SetSteeringDelta`, `SetThrottleDelta`, `SetBrakingDelta` and
    /// `SetClutchDelta` at once. A non-finite increment is rejected with the state
    /// unchanged.
    pub fn set_deltas(
        &mut self,
        steering: f64,
        throttle: f64,
        braking: f64,
        clutch: f64,
    ) -> Option<()> {
        let delta = [steering, throttle, braking, clutch];
        delta
            .iter()
            .all(|d| d.is_finite())
            .then(|| self.delta = delta)
    }

    /// The increments: steering, throttle, braking and clutch.
    pub fn deltas(&self) -> [f64; 4] {
        self.delta
    }

    /// `SetStepsize`: the internal step in s. A step that is not positive and
    /// finite is rejected.
    pub fn set_step_size(&mut self, step: f64) -> Option<()> {
        (step.is_finite() && step > 0.).then(|| self.step = step)
    }

    pub fn step_size(&self) -> f64 {
        self.step
    }

    /// `SetGains` in 1/s; Chrono's default arguments are 1. A non-finite gain is
    /// rejected with the state unchanged.
    pub fn set_gains(
        &mut self,
        steering: f64,
        throttle: f64,
        braking: f64,
        clutch: f64,
    ) -> Option<()> {
        let gain = [steering, throttle, braking, clutch];
        gain.iter().all(|g| g.is_finite()).then(|| self.gain = gain)
    }

    /// The gains: steering, throttle, braking and clutch.
    pub fn gains(&self) -> [f64; 4] {
        self.gain
    }

    /// `IncreaseThrottle`: one throttle increment; with a positive throttle target
    /// the braking target drops by three braking increments.
    pub fn increase_throttle(&mut self) {
        let t = &mut self.target;
        t[THROTTLE] = clamp(t[THROTTLE] + self.delta[THROTTLE], 0., 1.);
        if t[THROTTLE] > 0. {
            t[BRAKING] = clamp(t[BRAKING] - self.delta[BRAKING] * 3., 0., 1.);
        }
    }

    /// `DecreaseThrottle`: three throttle increments down; at zero throttle target
    /// the braking target rises by one braking increment.
    pub fn decrease_throttle(&mut self) {
        let t = &mut self.target;
        t[THROTTLE] = clamp(t[THROTTLE] - self.delta[THROTTLE] * 3., 0., 1.);
        if t[THROTTLE] <= 0. {
            t[BRAKING] = clamp(t[BRAKING] + self.delta[BRAKING], 0., 1.);
        }
    }

    /// `SteeringLeft`.
    pub fn steering_left(&mut self) {
        let t = &mut self.target[STEERING];
        *t = clamp(*t + self.delta[STEERING], -1., 1.);
    }

    /// `SteeringRight`.
    pub fn steering_right(&mut self) {
        let t = &mut self.target[STEERING];
        *t = clamp(*t - self.delta[STEERING], -1., 1.);
    }

    /// `IncreaseClutch`.
    pub fn increase_clutch(&mut self) {
        let t = &mut self.target[CLUTCH];
        *t = clamp(*t + self.delta[CLUTCH], 0., 1.);
    }

    /// `DecreaseClutch`.
    pub fn decrease_clutch(&mut self) {
        let t = &mut self.target[CLUTCH];
        *t = clamp(*t - self.delta[CLUTCH], 0., 1.);
    }

    /// `SteeringCenter`: releases both steering keys and zeroes the steering target.
    pub fn steering_center(&mut self) {
        self.keys[InputKey::SteerLeft as usize] = false;
        self.keys[InputKey::SteerRight as usize] = false;
        self.target[STEERING] = 0.;
    }

    /// `ReleasePedals`: releases the pedal keys and zeroes the pedal targets.
    pub fn release_pedals(&mut self) {
        for key in [InputKey::Throttle, InputKey::Brake, InputKey::Clutch] {
            self.keys[key as usize] = false;
        }
        self.target[THROTTLE] = 0.;
        self.target[BRAKING] = 0.;
        self.target[CLUTCH] = 0.;
    }

    /// `Advance`: move the inputs toward their targets over `step` s. `None`, with
    /// the state unchanged, for a non-finite step or one that needs more than
    /// [Self::MAX_SUBSTEPS] sub-steps. A step that is not positive does nothing.
    pub fn advance(&mut self, step: f64) -> Option<()> {
        if !step.is_finite() || step / self.step > Self::MAX_SUBSTEPS {
            return None;
        }
        if self.mode != InputMode::Keyboard {
            return Some(());
        }
        if self.keyboard == KeyboardMode::Held {
            let [throttle, brake, left, right, clutch] = self.keys.map(f64::from);
            self.target[THROTTLE] = if throttle == 1. && brake == 0. {
                1.
            } else {
                0.
            };
            self.target[BRAKING] = brake;
            self.target[STEERING] = left - right;
            self.target[CLUTCH] = clutch;
        }
        let mut t = 0.;
        while t < step {
            let h = self.step.min(step - t);
            let i = &mut self.inputs;
            let rate = |k: usize, value: f64| self.gain[k] * (self.target[k] - value);
            let [ds, dt, db, dc] = [
                rate(STEERING, i.steering),
                rate(THROTTLE, i.throttle),
                rate(BRAKING, i.brake),
                rate(CLUTCH, i.clutch),
            ];
            i.throttle = clamp(i.throttle + h * dt, 0., 1.);
            i.steering = clamp(i.steering + h * ds, -1., 1.);
            i.brake = clamp(i.brake + h * db, 0., 1.);
            i.clutch = clamp(i.clutch + h * dc, 0., 1.);
            t += h;
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn first_order_response() {
        let mut d = InteractiveDriver::new();
        for _ in 0..10 {
            d.steering_left();
        }
        assert!((d.targets()[0] - 0.2).abs() < 1e-15);
        d.advance(1e-3).unwrap();
        // One Euler step: 4 * 0.2 * 1e-3.
        assert!((d.inputs().steering - 8e-4).abs() < 1e-17);
        d.set_input_mode(InputMode::Lock);
        let before = d.inputs();
        d.advance(1.).unwrap();
        assert_eq!(d.inputs(), before);
        d.set_input_mode(InputMode::Joystick);
        assert_eq!(d.input_mode(), InputMode::Lock);
    }

    #[test]
    fn rejections_keep_the_state() {
        let mut d = InteractiveDriver::new();
        d.increase_throttle();
        let before = d.clone();
        assert!(d.set_step_size(0.).is_none());
        assert!(d.set_step_size(-1e-3).is_none());
        assert!(d.set_gains(1., f64::NAN, 1., 1.).is_none());
        assert!(d.set_deltas(1., 1., f64::INFINITY, 1.).is_none());
        assert!(d.advance(f64::NAN).is_none());
        assert!(d.advance(1.7e4).is_none());
        assert_eq!(d, before);
    }
}
