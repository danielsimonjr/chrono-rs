//! ChTrackTestRig replayed from the real class with its full dynamics
//! (src/tests/rust/track-test-rig.sh): the posts that the rig places under the road wheels
//! of M113 single-pin and double-pin assemblies, with and without the track, the ride
//! height offset, the post locations of the driver, and per step the throttle input, the
//! sprocket axle load, the displacement inputs, the actuator setpoints and their rates, with a data
//! driver, with an interactive driver that gives a throttle during the delay, and with
//! the road driver on an M113_RS assembly whose sprocket is behind the idler.
//!
//! Tolerance: 1e-12 relative to max(1, |value|). The post positions follow the arm
//! placement of the suspensions, done with quaternions here and rotation matrices in C++;
//! the inputs are a few products and sums done in the same order as in C++.
use chrono_rs::driveline::track::{
    TestRigDataDriver, TestRigInteractiveDriver, TestRigRoadDriver, TrackAssemblyDescription,
    TrackTestRig,
};

const TOLERANCE: f64 = 1e-12;
const FILES: [&str; 4] = [
    "M113/track_assembly/M113_TrackAssemblySinglePin_Left.json",
    "M113/track_assembly/M113_TrackAssemblyDoublePin_Right.json",
    "M113/track_assembly/M113_TrackAssemblySinglePin_Right.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json",
];

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

fn rig(file: usize, track: bool) -> TrackTestRig {
    let description = TrackAssemblyDescription::from_json(&data(FILES[file]).unwrap()).unwrap();
    TrackTestRig::new(&description.load(data).unwrap(), track).unwrap()
}

enum Driver {
    Data(TestRigDataDriver),
    Keys(TestRigInteractiveDriver),
    Road(TestRigRoadDriver),
}

fn compare(worst: &mut f64, got: &[f64], expected: &[f64], what: &str) {
    assert_eq!(got.len(), expected.len(), "{what}");
    for (k, (a, b)) in got.iter().zip(expected).enumerate() {
        let error = (a - b).abs() / b.abs().max(1.);
        *worst = worst.max(error);
        assert!(error <= TOLERANCE, "{what} number {k}: {a} vs {b}");
    }
}

#[test]
fn rig_matches_the_real_class() {
    let (mut worst, mut steps) = (0f64, 0);
    let mut current: Option<(TrackTestRig, Driver)> = None;
    for line in include_str!("track-test-rig.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        if r[0] == 0. {
            let (file, track, kind) = (r[2] as usize, r[3] != 0., r[4] as u8);
            let mut rig = rig(file, track);
            rig.compiled_quirks = true;
            rig.set_initial_ride_height(r[5]).unwrap();
            rig.set_displacement_limit(r[6]).unwrap();
            rig.set_displacement_delay(r[7]).unwrap();
            rig.set_max_torque(r[8]).unwrap();
            let n = r[11] as usize;
            assert_eq!(rig.posts().len(), n);
            let mut got = vec![
                rig.displacement_offset(),
                rig.ride_height(),
                rig.post_radius(),
            ];
            for (p, l) in rig.posts().iter().zip(rig.driver_locations()) {
                got.extend([p.x, p.y, p.z, *l]);
            }
            compare(&mut worst, &got, &r[12..], &format!("case {} layout", r[1]));
            let driver = if kind == 2 {
                let text = data("M113_RS/test_rig/TTR_road.dat").unwrap();
                let locations = rig.driver_locations();
                let mut d =
                    TestRigRoadDriver::from_text(&text, r[10], locations, rig.delay()).unwrap();
                // The rig scales the slope that the C++ road driver reports.
                d.compiled_quirks = true;
                Driver::Road(d)
            } else if kind == 1 {
                let mut d = TestRigInteractiveDriver::new(n, rig.delay()).unwrap();
                (0..10).for_each(|_| d.increase_throttle());
                (0..25).for_each(|_| d.increase_post());
                d.next_post();
                (0..40).for_each(|_| d.decrease_post());
                Driver::Keys(d)
            } else {
                let text = data("M113/test_rig/TTR_inputs.dat").unwrap();
                Driver::Data(TestRigDataDriver::from_text(&text, n, rig.delay()).unwrap())
            };
            current = Some((rig, driver));
            continue;
        }
        let (rig, driver) = current.as_mut().unwrap();
        let time = r[3];
        let inputs = match driver {
            Driver::Data(d) => d.inputs().clone(),
            Driver::Keys(d) => d.inputs().clone(),
            Driver::Road(d) => d.inputs().clone(),
        };
        let command = rig.advance(time, &inputs).unwrap();
        match driver {
            Driver::Data(d) => d.synchronize(time).unwrap(),
            Driver::Keys(d) => d.synchronize(time).unwrap(),
            Driver::Road(d) => d.synchronize(time).unwrap(),
        }
        let mut got = vec![command.throttle, command.axle_load];
        for i in 0..command.setpoint.len() {
            got.extend([
                command.displacement[i],
                command.setpoint[i],
                command.setpoint_speed[i],
            ]);
        }
        compare(
            &mut worst,
            &got,
            &r[4..],
            &format!("case {} step {}", r[1], r[2]),
        );
        assert_eq!(
            command.axle_load.is_sign_negative(),
            r[5].is_sign_negative()
        );
        steps += 1;
    }
    assert_eq!(steps, 42);
    println!("track test rig: {steps} steps, largest relative error {worst:e}");
}

#[test]
fn delay_zeroes_the_inputs_by_default() {
    let mut rig = rig(2, false);
    rig.set_displacement_delay(0.01).unwrap();
    rig.set_max_torque(4000.).unwrap();
    rig.set_initial_ride_height(0.6).unwrap();
    let mut keys = TestRigInteractiveDriver::new(5, 0.01).unwrap();
    (0..10).for_each(|_| keys.increase_throttle());
    keys.increase_post();
    let during = rig.advance(0.005, keys.inputs()).unwrap();
    assert_eq!((during.throttle, during.axle_load), (0., -0.));
    assert!(during.displacement.iter().all(|&d| d == 0.));
    // The setpoint ramps to the offset over the delay.
    assert!((during.setpoint[0] - 0.5 * rig.displacement_offset()).abs() < 1e-15);
    rig.compiled_quirks = true;
    let quirk = rig.advance(0.005, keys.inputs()).unwrap();
    assert!((quirk.axle_load + 4000. * 0.2).abs() < 1e-9);
    // After the delay both agree.
    rig.compiled_quirks = false;
    let after = rig.advance(0.02, keys.inputs()).unwrap();
    assert!((after.axle_load + 4000. * 0.2).abs() < 1e-9);
    assert_eq!(after.setpoint[0], rig.displacement_offset());
}

#[test]
fn rejections_leave_the_rig_unchanged() {
    let mut rig = rig(0, true);
    let before = rig.clone();
    assert!(rig.set_displacement_delay(-1.).is_none());
    assert!(rig.set_displacement_delay(f64::NAN).is_none());
    assert!(rig.set_displacement_limit(f64::INFINITY).is_none());
    assert!(rig.set_max_torque(f64::NAN).is_none());
    assert!(rig.set_initial_ride_height(f64::NAN).is_none());
    assert_eq!(rig, before);
    let inputs = TestRigInteractiveDriver::new(5, 0.)
        .unwrap()
        .inputs()
        .clone();
    assert!(rig.advance(-1e-3, &inputs).is_none());
    assert!(rig.advance(f64::NAN, &inputs).is_none());
    let three = TestRigInteractiveDriver::new(3, 0.)
        .unwrap()
        .inputs()
        .clone();
    assert!(rig.advance(0., &three).is_none());
    // A ride height that is not positive leaves the posts where they are.
    rig.set_initial_ride_height(-1.).unwrap();
    assert_eq!(rig.displacement_offset(), 0.);
}

/// `Initialize` moves the posts only for a positive ride height: a zero or negative
/// height leaves the offset at zero, a positive one brings post 0 to minus the height.
#[test]
fn only_a_positive_ride_height_moves_the_posts() {
    let mut rig = rig(2, false);
    for height in [0., -0.3] {
        rig.set_initial_ride_height(height).unwrap();
        assert_eq!(rig.displacement_offset(), 0.);
    }
    rig.set_initial_ride_height(0.6).unwrap();
    assert_eq!(rig.displacement_offset(), -0.6 - rig.posts()[0].z);
    assert!(rig.set_initial_ride_height(f64::NAN).is_none());
}
