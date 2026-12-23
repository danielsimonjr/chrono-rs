//! Replay the ChTransmission gear state machine against the C++ table.
use chrono_rs::{
    powertrain::DriveMode,
    vehicle_core::{GearBox, ShiftEvent, ShiftMode, TransmissionKind, NEUTRAL_GEAR_RATIO},
};

/// Gears and counts are integers and ratios are copied: exact comparison.
fn rows() -> Vec<Vec<f64>> {
    include_str!("vehicle-transmission.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn gears(kind: TransmissionKind, case: usize) -> (Vec<f64>, f64) {
    match (kind, case) {
        (TransmissionKind::Automatic, 0) => (vec![0.2, 0.4, 0.8], 0.1),
        (TransmissionKind::Automatic, 1) => (vec![0.5], -0.3),
        (TransmissionKind::Automatic, _) => (vec![0.3, 0.6], 0.),
        (TransmissionKind::Manual, 0) => (vec![0.3, 0.5, 0.7, 1.0], -0.2),
        (TransmissionKind::Manual, _) => (vec![0.25], 0.15),
    }
}

fn mode(i: f64) -> DriveMode {
    [DriveMode::Forward, DriveMode::Neutral, DriveMode::Reverse][i as usize]
}

fn mode_index(m: Option<DriveMode>) -> f64 {
    match m {
        None => -1.,
        Some(DriveMode::Forward) => 0.,
        Some(DriveMode::Neutral) => 1.,
        Some(DriveMode::Reverse) => 2.,
    }
}

fn shift_index(m: Option<ShiftMode>) -> f64 {
    match m {
        None => -1.,
        Some(ShiftMode::Automatic) => 0.,
        Some(ShiftMode::Manual) => 1.,
    }
}

#[test]
fn gear_state_machine_matches_cpp() {
    let rows = rows();
    assert_eq!(rows.len(), 85);
    let mut gearbox: Option<GearBox> = None;
    let (mut shifts, mut neutral) = (0., 0.);
    // After a rejected out-of-range gear the C++ state diverges (it stores the
    // gear); later rows compare gear and ratio only.
    let mut diverged = false;
    let mut rejected = 0;
    for r in &rows {
        let kind = if r[0] == 0. {
            TransmissionKind::Automatic
        } else {
            TransmissionKind::Manual
        };
        let (op, arg) = (r[3], r[4] as i32);
        if op == 0. {
            // The constructor state before Initialize: gear -1, neutral ratio, no gears.
            assert_eq!(&r[5..10], &[-1., NEUTRAL_GEAR_RATIO, -1., 0., 0.]);
            gearbox = None;
            diverged = false;
            continue;
        }
        let event = if op == 1. {
            let (fwd, rev) = gears(kind, r[1] as usize);
            let g = GearBox::new(kind, &fwd, rev).unwrap();
            gearbox = Some(g);
            (shifts, neutral) = (0., 0.);
            ShiftEvent::Gear
        } else {
            let g = gearbox.as_mut().unwrap();
            match op as u8 {
                2 => {
                    if arg < -1 || arg > g.max_gear() {
                        let before = g.clone();
                        assert!(g.set_gear(arg).is_none());
                        assert_eq!(*g, before);
                        diverged = true;
                        rejected += 1;
                        continue;
                    }
                    g.set_gear(arg).unwrap()
                }
                3 => g.shift_up(),
                4 => g.shift_down(),
                5 => g.set_drive_mode(mode(r[4])).unwrap(),
                6 => {
                    let m = if arg == 0 {
                        ShiftMode::Automatic
                    } else {
                        ShiftMode::Manual
                    };
                    assert!(g.set_shift_mode(m));
                    ShiftEvent::Unchanged
                }
                _ => unreachable!(),
            }
        };
        match event {
            ShiftEvent::Gear => shifts += 1.,
            ShiftEvent::Neutral => neutral += 1.,
            ShiftEvent::Unchanged => {}
        }
        let g = gearbox.as_ref().unwrap();
        let where_ = format!("type {} case {} step {}", r[0], r[1], r[2]);
        assert_eq!(f64::from(g.gear()), r[5], "{where_}");
        assert_eq!(g.ratio(), r[6], "{where_}");
        assert_eq!(f64::from(g.max_gear()), r[7], "{where_}");
        if !diverged {
            assert_eq!((shifts, neutral), (r[8], r[9]), "{where_}");
        }
        assert_eq!(mode_index(g.drive_mode()), r[10], "{where_}");
        assert_eq!(shift_index(g.shift_mode()), r[11], "{where_}");
    }
    assert_eq!(rejected, 4);
}

#[test]
fn rejections_keep_state() {
    for kind in [TransmissionKind::Automatic, TransmissionKind::Manual] {
        assert!(GearBox::new(kind, &[], -0.1).is_none());
        assert!(GearBox::new(kind, &[0.5, f64::INFINITY], -0.1).is_none());
        assert!(GearBox::new(kind, &[0.5], f64::NAN).is_none());
        assert!(GearBox::new(kind, &vec![0.1; 256], -0.1).is_none());
        let mut g = GearBox::new(kind, &vec![0.1; 255], -0.1).unwrap();
        assert_eq!(g.max_gear(), 255);
        assert_eq!(g.set_gear(255), Some(ShiftEvent::Gear));
        let before = g.clone();
        for gear in [256, -2, i32::MIN, i32::MAX] {
            assert!(g.set_gear(gear).is_none());
            assert_eq!(g, before);
        }
    }
    let mut manual = GearBox::new(TransmissionKind::Manual, &[0.5], -0.1).unwrap();
    let before = manual.clone();
    assert!(manual.set_drive_mode(DriveMode::Reverse).is_none());
    assert!(!manual.set_shift_mode(ShiftMode::Manual));
    assert_eq!(manual, before);
}
