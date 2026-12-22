//! Replay the real ChRobotActuation phase machine over twelve driver set-ups.
//! The tolerance is 1e-11: the interpolation is closed-form arithmetic on
//! dyadic table values and one exponential.
use chrono_rs::robot::{ActuationError, Phase, RobotActuation};

const CSV: &str = include_str!("robot-actuation.csv");
const START: &str = include_str!("robot-actuation-start.txt");
const CYCLE: &str = include_str!("robot-actuation-cycle.txt");
const STOP: &str = include_str!("robot-actuation-stop.txt");
const TOLERANCE: f64 = 1e-11;

struct Case {
    start: bool,
    newline: bool,
    repeat: bool,
    driven: bool,
    offsets: (f64, f64),
    steps: usize,
    force: Option<(usize, usize)>,
}

const fn case(
    start: bool,
    newline: bool,
    repeat: bool,
    driven: bool,
    offsets: (f64, f64),
    steps: usize,
    force: Option<(usize, usize)>,
) -> Case {
    Case {
        start,
        newline,
        repeat,
        driven,
        offsets,
        steps,
        force,
    }
}

const CASES: [Case; 12] = [
    case(true, true, false, false, (0.5, 0.75), 160, None),
    case(true, true, true, false, (0.5, 0.75), 192, None),
    case(false, true, false, false, (0.25, 0.5), 128, None),
    case(false, false, false, false, (0.25, 0.5), 128, None),
    case(false, false, true, false, (0.25, 0.5), 160, None),
    case(false, true, true, false, (0.25, 0.5), 160, None),
    case(true, false, true, false, (0.5, 0.75), 192, None),
    case(true, true, true, true, (0.5, 0.75), 128, None),
    case(true, true, true, false, (0.5, 0.75), 160, Some((40, 3))),
    case(true, true, true, false, (0.5, 0.75), 160, Some((60, 4))),
    case(false, true, true, false, (0.25, 0.5), 160, Some((50, 1))),
    case(false, true, true, false, (0.25, 0.5), 160, Some((70, 0))),
];

fn text(s: &str, newline: bool) -> &str {
    if newline {
        s
    } else {
        s.trim_end()
    }
}

#[test]
fn replays_every_phase_and_table_end() {
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), CASES.iter().map(|c| c.steps + 1).sum::<usize>());
    let mut next = rows.iter();
    let mut worst = 0f64;
    let mut changes = [0usize; 12];
    for (c, k) in CASES.iter().enumerate() {
        let start = k.start.then(|| text(START, k.newline));
        let mut driver =
            RobotActuation::new(3, start, text(CYCLE, k.newline), Some(STOP), k.repeat).unwrap();
        assert!(driver.set_time_offsets(k.offsets.0, k.offsets.1));
        driver.set_driving_mode(k.driven);
        for i in 0..=k.steps {
            let row = next.next().unwrap();
            assert_eq!((row[0] as usize, row[1] as usize), (c, i));
            if let Some((step, phase)) = k.force {
                assert_eq!(row[3], if i == step { phase as f64 } else { -1. });
                if i == step {
                    driver.set_phase(Phase::from_index(phase).unwrap());
                }
            }
            if k.driven {
                driver.set_actuation(&row[5..8]).unwrap();
            }
            let change = driver.update(row[2]).unwrap();
            let expected = (row[8] >= 0.).then(|| {
                (
                    Phase::from_index(row[8] as usize).unwrap(),
                    Phase::from_index(row[9] as usize).unwrap(),
                )
            });
            assert_eq!(change, expected, "case {c} step {i}");
            changes[c] += usize::from(change.is_some());
            assert_eq!(driver.phase().index() as f64, row[10], "case {c} step {i}");
            for (a, b) in driver.actuation().iter().zip(&row[11..14]) {
                worst = worst.max((a - b).abs());
                assert!((a - b).abs() < TOLERANCE, "case {c} step {i}: {a} vs {b}");
            }
        }
    }
    assert!(next.next().is_none());
    // Every case leaves Pose and Hold. The repeating ones restart the cycle.
    assert!(changes.iter().all(|&n| n >= 2), "{changes:?}");
    assert!(changes[1] > 3 && changes[4] > 3 && changes[5] > 3);
    println!(
        "robot-actuation: {} samples, largest error {worst:e}",
        CSV.lines().count()
    );
}

#[test]
fn rejects_bad_input_without_a_state_change() {
    let ragged = "0 1 2\n1 2\n";
    assert_eq!(
        RobotActuation::new(3, None, ragged, None, false).err(),
        Some(ActuationError::Table("cycle"))
    );
    assert_eq!(
        RobotActuation::new(3, Some(ragged), CYCLE, None, false).err(),
        Some(ActuationError::Table("start"))
    );
    let mut driver = RobotActuation::new(3, Some(START), CYCLE, Some(STOP), false).unwrap();
    assert!(driver.has_stop_table());
    assert_eq!(driver.update(f64::INFINITY), Err(ActuationError::Time));
    assert!(!driver.set_time_offsets(-1.0, 1.0));
    assert_eq!(
        driver.set_actuation(&[0.0; 2]),
        Err(ActuationError::Actuation)
    );
    assert_eq!(driver.phase(), Phase::Pose);
    assert_eq!(driver.actuation(), [0.0; 3]);
}
