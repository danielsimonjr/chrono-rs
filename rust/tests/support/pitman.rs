//! Optional controls for the Pitman arm replays in wheeled-jacobian.md.
//! The compiled-row tests and their limits always run, even when reporting.
pub fn enabled() -> bool {
    std::env::var("CHRONO_PITMAN_PAIRS").as_deref() == Ok("1")
}

/// Absolute maximum per data column and the first sample at which it occurs.
/// Rows start with the step, except for chassis loads (variant, step).
pub fn report(
    label: &str,
    compiled: bool,
    observed: &[Vec<f64>],
    expected: &[Vec<f64>],
    step: usize,
    first: usize,
    gear: Option<usize>,
) {
    assert_eq!(observed.len(), expected.len());
    let mut worst = vec![(0., expected[0][step]); observed[0].len() - first];
    for (r, c) in observed.iter().zip(expected) {
        assert_eq!(r[..=step], c[..=step]);
        if let Some(k) = gear {
            assert_eq!(r[k], c[k], "{label} gear at {}", c[step]);
        }
        for (k, value) in worst.iter_mut().enumerate() {
            let e = (r[k + first] - c[k + first]).abs();
            assert!(e.is_finite());
            if e > value.0 {
                *value = (e, c[step]);
            }
        }
    }
    let values = worst
        .iter()
        .map(|(error, step)| format!("{error:.6e}({step})"))
        .collect::<Vec<_>>()
        .join(" ");
    eprintln!("pitman {label} compiled={compiled} {values}");
}
