//! ChInteractiveDriver replayed from the real class (src/tests/rust/interactive-driver.sh):
//! a script of key presses, held keys, mode changes, settings and Advance calls. The Euler
//! sub-steps run the same operations in the same order, so the tolerance is 1e-15 relative to
//! max(1, |value|).
use chrono_rs::driver::{InputKey, InputMode, InteractiveDriver, KeyboardMode};

const TOLERANCE: f64 = 1e-15;
const KEYS: [InputKey; 5] = [
    InputKey::Throttle,
    InputKey::Brake,
    InputKey::SteerLeft,
    InputKey::SteerRight,
    InputKey::Clutch,
];

fn input_mode(code: f64) -> InputMode {
    [InputMode::Lock, InputMode::Keyboard, InputMode::Joystick][code as usize]
}

fn keyboard_mode(code: f64) -> KeyboardMode {
    [KeyboardMode::Cumulative, KeyboardMode::Held][code as usize]
}

fn act(d: &mut InteractiveDriver, action: usize, a: f64) {
    match action {
        0 => d.increase_throttle(),
        1 => d.decrease_throttle(),
        2 => d.steering_left(),
        3 => d.steering_right(),
        4 => d.increase_clutch(),
        5 => d.decrease_clutch(),
        6 => d.steering_center(),
        7 => d.release_pedals(),
        8 => d.advance(a).unwrap(),
        9 => d.set_input_mode(input_mode(a)),
        10 => d.set_keyboard_mode(keyboard_mode(a)),
        11 => d.set_default_keyboard_mode(keyboard_mode(a)),
        12 => d.set_key_state(KEYS[a as usize / 2], a as usize % 2 == 1),
        13 => d.release_all_keys(),
        14 => d.set_step_size(a).unwrap(),
        15 => d.set_gains(a, 2. * a, a / 2., 3. * a).unwrap(),
        16 => d.set_deltas(a, 2. * a, a / 2., 3. * a).unwrap(),
        _ => panic!("action {action}"),
    }
}

#[test]
fn driver_matches_the_real_class() {
    let mut driver: Option<(f64, InteractiveDriver)> = None;
    let (mut worst, mut rows) = (0f64, 0);
    for line in include_str!("interactive-driver.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        if driver.as_ref().is_none_or(|(case, _)| *case != r[0]) {
            driver = Some((r[0], InteractiveDriver::new()));
        }
        let d = &mut driver.as_mut().unwrap().1;
        for _ in 0..r[2] as usize {
            act(d, r[1] as usize, r[3]);
        }
        assert_eq!(d.input_mode() as usize as f64, r[4], "{line}");
        assert_eq!(d.keyboard_mode() as usize as f64, r[5], "{line}");
        let i = d.inputs();
        let actual = [
            d.targets().as_slice(),
            &[i.steering, i.throttle, i.brake, i.clutch],
        ]
        .concat();
        for (k, (a, e)) in actual.iter().zip(&r[6..]).enumerate() {
            let error = (a - e).abs() / e.abs().max(1.);
            worst = worst.max(error);
            assert!(error <= TOLERANCE, "{line} number {k}: {a} vs {e}");
        }
        rows += 1;
    }
    assert_eq!(rows, 68);
    println!("interactive driver: {rows} rows, largest relative error {worst:.3e}");
}

#[test]
fn held_keys_and_default_mode() {
    let mut d = InteractiveDriver::new();
    d.set_default_keyboard_mode(KeyboardMode::Held);
    assert_eq!(d.keyboard_mode(), KeyboardMode::Held);
    // A default after the application chose a mode is ignored.
    d.set_keyboard_mode(KeyboardMode::Cumulative);
    d.set_default_keyboard_mode(KeyboardMode::Held);
    assert_eq!(d.keyboard_mode(), KeyboardMode::Cumulative);
    d.set_keyboard_mode(KeyboardMode::Held);
    d.set_key_state(InputKey::Throttle, true);
    d.set_key_state(InputKey::Brake, true);
    d.set_key_state(InputKey::SteerRight, true);
    d.advance(0.).unwrap();
    // Throttle and brake held: the brake wins; steering right is -1.
    assert_eq!(d.targets(), [-1., 0., 1., 0.]);
}
