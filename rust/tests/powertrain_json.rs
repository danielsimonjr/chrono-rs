//! Chrono vehicle powertrain files and staggered component synchronization.
use chrono_rs::powertrain::{ConfiguredPowertrain, DriveMode::*, EngineModel, TransmissionModel};
use std::f64::consts::PI;

macro_rules! vehicle {
    ($path:literal) => {
        include_str!(concat!("../../data/vehicle/", $path))
    };
}

const SIMPLE: &str = vehicle!("hmmwv/powertrain/HMMWV_EngineSimple.json");
const MAP: &str = vehicle!("hmmwv/powertrain/HMMWV_EngineSimpleMap.json");
const GEARS: &str = vehicle!("hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.json");
const CVT: &str = vehicle!("hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleCVT.json");
const RPM: f64 = PI / 30.;

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-9, "{a} vs {b}");
}

#[test]
fn all_41_engine_and_transmission_files_synchronize_in_vehicle_pairs() {
    let fixtures = [
        (
            vehicle!("M113/powertrain/M113_EngineSimple.json"),
            vehicle!("M113/powertrain/M113_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("M113/powertrain/M113_EngineSimpleMap.json"),
            vehicle!("M113/powertrain/M113_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("M113_RS/powertrain/M113_EngineSimple.json"),
            vehicle!("M113_RS/powertrain/M113_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("M113_RS/powertrain/M113_EngineSimpleMap.json"),
            vehicle!("M113_RS/powertrain/M113_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("MAN/powertrain/MAN_7t_EngineSimpleMap.json"),
            vehicle!("MAN/powertrain/MAN_7t_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("Marder/powertrain/Marder_EngineSimple.json"),
            vehicle!("Marder/powertrain/Marder_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("Marder/powertrain/Marder_EngineSimpleMap.json"),
            vehicle!("Marder/powertrain/Marder_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("Nissan_Patrol/json/suv_EngineSimple.json"),
            vehicle!("Nissan_Patrol/json/suv_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("Polaris/Polaris_EngineSimpleMap.json"),
            vehicle!("Polaris/Polaris_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("VW_microbus/json/van_EngineSimpleMap.json"),
            vehicle!("VW_microbus/json/van_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("articulated_chassis/ACV_EngineSimpleMap.json"),
            vehicle!("articulated_chassis/ACV_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("audi/json/audi_EngineSimpleMap.json"),
            vehicle!("audi/json/audi_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("citybus/powertrain/CityBus_EngineSimpleMap.json"),
            vehicle!("citybus/powertrain/CityBus_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("duro/powertrain/duro_engine_simple_map.json"),
            vehicle!("duro/powertrain/duro_automatic_transmission_simple_map.json"),
        ),
        (
            vehicle!("gator/json/Gator_EngineSimple.json"),
            vehicle!("gator/json/Gator_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("gclass/powertrain/G500_EngineSimpleMap.json"),
            vehicle!("gclass/powertrain/G500_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("generic/powertrain/EngineSimple.json"),
            vehicle!("generic/powertrain/AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("hmmwv/powertrain/HMMWV_EngineSimple.json"),
            vehicle!("hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleCVT.json"),
        ),
        (
            vehicle!("hmmwv/powertrain/HMMWV_EngineSimpleMap.json"),
            vehicle!("hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("sedan/powertrain/Sedan_EngineSimpleMap.json"),
            vehicle!("sedan/powertrain/Sedan_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("truck/json/truck_EngineSimple.json"),
            vehicle!("truck/json/truck_AutomaticTransmissionSimpleMap.json"),
        ),
        (
            vehicle!("uaz/powertrain/UAZBUS_EngineSimpleMap.json"),
            vehicle!("uaz/powertrain/UAZBUS_AutomaticTransmissionSimpleMap.json"),
        ),
    ];
    for (engine, transmission) in fixtures {
        let model = EngineModel::from_json(engine).unwrap_or_else(|| panic!("engine {engine}"));
        TransmissionModel::from_json(transmission)
            .unwrap_or_else(|| panic!("transmission {transmission}"));
        let mut assembly = ConfiguredPowertrain::from_json(engine, transmission).unwrap();
        let mut previous_torque = 0.;
        let mut previous_speed = 0.;
        for (speed, throttle) in [(0., 1.), (50., 0.25), (100., 0.), (30., 0.75)] {
            let output = assembly.synchronize(speed, throttle, Forward).unwrap();
            close(output.motor_speed, speed / output.ratio);
            close(
                output.motor_torque,
                model.torque(previous_speed, throttle).unwrap(),
            );
            let efficiency = if transmission == CVT { 0.8 } else { 1. };
            close(
                output.shaft_torque,
                efficiency * previous_torque / output.ratio,
            );
            previous_torque = output.motor_torque;
            previous_speed = output.motor_speed;
        }
    }
}
#[test]
fn simple_engine_power_limit_and_rpm_mapped_engine_interpolation() {
    let engine = EngineModel::from_json(SIMPLE).unwrap();
    close(engine.torque(0., 0.5).unwrap(), 165.);
    close(engine.torque(500., 0.75).unwrap(), 165.);
    close(engine.torque(10000., 1.).unwrap(), 0.);
    let engine = EngineModel::from_json(MAP).unwrap();
    // At 1050 RPM the full-throttle map averages 579 and 650. The
    // zero-throttle map interpolates between -50 and -70 over 1000 RPM.
    close(
        engine.torque(1050. * RPM, 0.25).unwrap(),
        0.25 * 614.5 - 0.75 * 51.,
    );
    close(engine.torque(-200., 1.).unwrap(), 300. + 82. / 9.);
    close(engine.torque(10000., 1.).unwrap(), 79.); // clamped at 2600 RPM
    assert!(engine.torque(f64::NAN, 1.).is_none());
    assert!(engine.torque(10., 1.01).is_none());
}

#[test]
fn forward_shifts_use_previous_speed_one_band_at_a_time() {
    let mut drive = ConfiguredPowertrain::from_json(SIMPLE, GEARS).unwrap();
    // First upshift at 2226 RPM. Second upshift at 2225 RPM.
    for (speed, gear, ratio) in [
        (2225.5 * RPM * 0.1708, 1, 0.1708),
        (2226.5 * RPM * 0.1708, 1, 0.1708),
        (2225.5 * RPM * 0.2791, 2, 0.2791),
        (1001. * RPM * 0.4218, 3, 0.4218),
        (999. * RPM * 0.4218, 3, 0.4218),
        (0., 2, 0.2791),
        (0., 1, 0.1708),
    ] {
        let result = drive.synchronize(speed, 1., Forward).unwrap();
        assert_eq!(drive.gear(), gear);
        close(result.ratio, ratio);
        close(result.motor_speed, speed / ratio);
    }
}

#[test]
fn reverse_has_signed_motor_speed_and_neutral_uses_chrono_ratio() {
    let mut drive = ConfiguredPowertrain::from_json(SIMPLE, GEARS).unwrap();
    drive.synchronize(0., 0.5, Forward).unwrap();
    let reverse = drive.synchronize(-15.1, 1., Reverse).unwrap();
    assert_eq!(drive.gear(), -1);
    close(reverse.ratio, -0.151);
    close(reverse.motor_speed, -100.);
    close(reverse.shaft_torque, -165. / 0.151);
    let neutral = drive.synchronize(7., 0., Neutral).unwrap();
    assert_eq!(drive.gear(), 0);
    assert_eq!(neutral.ratio, 1e20);
    close(neutral.motor_speed * 1e20, 7.);
    close(neutral.shaft_torque * 1e20, 330.);
    let forward = drive.synchronize(100., 0.5, Forward).unwrap();
    assert_eq!(drive.gear(), 1);
    close(forward.shaft_torque, 0.);
}

#[test]
fn cvt_interpolates_absolute_speed_and_applies_efficiency_to_cached_torque() {
    let mut drive = ConfiguredPowertrain::from_json(SIMPLE, CVT).unwrap();
    let first = drive.synchronize(0., 0.5, Forward).unwrap();
    close(first.ratio, 0.1708);
    close(first.shaft_torque, 0.);
    let mid = drive.synchronize(-130.9, 1., Reverse).unwrap();
    let ratio = (0.1708 + 1.5361) / 2.;
    close(mid.ratio, ratio);
    close(mid.motor_speed, 130.9 / ratio);
    close(mid.shaft_torque, -0.8 * 165. / ratio);
    let high = drive.synchronize(400., 1., Forward).unwrap();
    close(high.ratio, 1.5361);
    close(high.shaft_torque, 0.8 * 330. / 1.5361);
    let coast = drive.synchronize(10., 0., Neutral).unwrap();
    close(coast.motor_speed, 10. / 0.1708);
    close(coast.shaft_torque, 0.);
}

#[test]
fn rejected_updates_leave_pending_shift_speed_and_torque_unchanged() {
    let mut drive = ConfiguredPowertrain::from_json(SIMPLE, GEARS).unwrap();
    let initial = drive.synchronize(85.4, 0.5, Forward).unwrap();
    close(initial.motor_speed, 500.);
    for (speed, throttle, mode) in [
        (f64::MAX, 1., Forward),
        (f64::NAN, 1., Neutral),
        (0., -0.2, Reverse),
        (0., f64::INFINITY, Forward),
    ] {
        assert!(drive.synchronize(speed, throttle, mode).is_none());
        assert_eq!(drive.gear(), 1);
    }
    let out = drive.synchronize(0., 1., Forward).unwrap();
    assert_eq!(drive.gear(), 2);
    close(out.shaft_torque, 165. / 0.2791);
    close(out.motor_torque, 220.);
}

#[test]
fn invalid_models_never_form_an_assembly() {
    for bad in [
        SIMPLE.replace("110000", "0"),
        MAP.replace("2600", "-1"),
        MAP.replace("Map Zero Throttle", "Unknown"),
        GEARS.to_owned(),
    ] {
        assert!(EngineModel::from_json(&bad).is_none());
        assert!(ConfiguredPowertrain::from_json(&bad, GEARS).is_none());
    }
    for bad in [
        // A zero reverse ratio would divide the motorshaft speed by zero.
        GEARS.replace("-0.151", "0"),
        GEARS.replace("0.1708", "0"),
        GEARS.replace("[ 1000, 2226 ],", ""),
        CVT.replace("238.0", "100.0"),
        CVT.replace("1.5361", "0.1"),
        SIMPLE.to_owned(),
    ] {
        assert!(TransmissionModel::from_json(&bad).is_none(), "{bad}");
        assert!(ConfiguredPowertrain::from_json(SIMPLE, &bad).is_none());
    }
}

#[test]
fn json_cvt_clamps_efficiency_before_initializing_the_operating_range() {
    for (value, expected) in [("0.4", 0.8), ("0.9", 0.9), ("1.5", 1.)] {
        let cvt = CVT.replace("0.8", value);
        let mut drive = ConfiguredPowertrain::from_json(SIMPLE, &cvt).unwrap();
        drive.synchronize(0., 1., Forward).unwrap();
        let output = drive.synchronize(0., 0., Forward).unwrap();
        close(output.shaft_torque * output.ratio, 330. * expected);
    }
}

#[test]
fn positive_reverse_ratio_is_negated_by_the_gear_box() {
    // ChTransmission::Initialize negates a positive reverse ratio, so a map
    // file with "Reverse Gear Ratio": 0.151 drives in reverse at -0.151.
    let text = GEARS.replace("-0.151", "0.151");
    assert_ne!(text, GEARS);
    let mut drive = ConfiguredPowertrain::from_json(SIMPLE, &text).unwrap();
    assert_eq!(drive.gear_box().map(|g| g.ratios()[0]), Some(-0.151));
    let reverse = drive.synchronize(-15.1, 1., Reverse).unwrap();
    assert_eq!(drive.gear(), -1);
    close(reverse.ratio, -0.151);
    let gears = drive.gear_box().unwrap();
    assert_eq!((gears.gear(), gears.ratio()), (-1, -0.151));
}

#[test]
fn upshift_needs_a_motor_speed_above_the_threshold() {
    // ChAutomaticTransmissionSimpleMap shifts up only for a motorshaft speed
    // strictly above the upshift point: M113 first gear, 1500 RPM, ratio 0.240.
    let up = 1500. * (PI / 30.);
    let mut shaft = up * 0.240;
    while shaft / 0.240 < up {
        shaft = shaft.next_up();
    }
    while shaft / 0.240 > up {
        shaft = shaft.next_down();
    }
    assert_eq!(shaft / 0.240, up);
    let mut drive = ConfiguredPowertrain::m113().unwrap();
    drive.synchronize(shaft, 0., Forward).unwrap();
    drive.synchronize(shaft, 0., Forward).unwrap();
    assert_eq!(drive.gear(), 1);
    drive
        .synchronize(shaft.next_up().next_up(), 0., Forward)
        .unwrap();
    drive.synchronize(0., 0., Forward).unwrap();
    assert_eq!(drive.gear(), 2);
}
