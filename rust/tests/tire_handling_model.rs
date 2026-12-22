//! Pac89, Pac02 and TMsimple tires: parameter files, mounting, rejection of
//! invalid input, checkpoint round trips and the documented behaviour where the
//! C++ divides by zero. The replay of the C++ sweeps is in tire_handling.rs.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
    wheel::{HandlingModel, Pac02Tire, Pac89Tire, Side, TMsimpleTire, WheelSpec},
};

const WHEEL: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const PAC89: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_Pac89Tire.json");
const SUV89: &str = include_str!("../../data/vehicle/Nissan_Patrol/json/suv_Pac89Tire.json");
const PAC02: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_Pac02Tire.json");
const HMMWV_TIR: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_Pac02Tire.tir");
const VAN02: &str = include_str!("../../data/vehicle/VW_microbus/json/van_Pac02Tire.json");
const TMS: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_TMsimpleTire.json");
const VAN_FULL: &str =
    include_str!("../../data/vehicle/VW_microbus/json/van_TMsimpleTireFull.json");
const VAN_LOAD: &str = include_str!("../../data/vehicle/VW_microbus/json/van_TMsimpleTire.json");

fn hmmwv02(compiled_quirks: bool) -> Pac02Tire {
    Pac02Tire::from_json_with(PAC02, compiled_quirks, |name| {
        (name == "hmmwv/tire/HMMWV_Pac02Tire.tir").then(|| HMMWV_TIR.to_owned())
    })
    .unwrap()
}

fn models() -> Vec<HandlingModel> {
    vec![
        Pac89Tire::from_json(PAC89).unwrap().into(),
        Pac89Tire::from_json(SUV89).unwrap().into(),
        TMsimpleTire::from_json(TMS).unwrap().into(),
        TMsimpleTire::from_json(VAN_FULL).unwrap().into(),
        TMsimpleTire::from_json(VAN_LOAD).unwrap().into(),
        hmmwv02(true).into(),
        hmmwv02(false).into(),
        Pac02Tire::from_json(VAN02).unwrap().into(),
    ]
}

fn world(model: &HandlingModel, side: Side) -> System {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let id = world.add_body(Body::new(10., Vec3::Z).unwrap());
    let rim = WheelSpec::from_json(WHEEL).unwrap();
    world
        .add_handling_wheel(id, rim, 0., model.clone(), side)
        .unwrap();
    world
}

fn pose(world: &mut System, z: f64, camber: f64, v: Vec3, spin: f64) {
    let body = world.body_mut(0).unwrap();
    body.position = Vec3::Z * z;
    body.orientation = Quat::from_axis_angle(Vec3::X, camber);
    body.velocity = v;
    body.angular_velocity = body.orientation.rotate(spin * Vec3::Y);
}

#[test]
fn bundled_parameter_files() {
    let p = Pac89Tire::from_json(PAC89).unwrap();
    assert_eq!(
        (p.radius, (p.width * 1000.).round(), p.friction),
        (0.464, 318., 0.8)
    );
    assert_eq!(p.vertical_curve.len(), 11);
    assert_eq!(p.a[2], 812.449795340733);
    assert!((p.gamma_limit - 3_f64.to_radians()).abs() < 1e-15);
    assert_eq!(
        Pac89Tire::from_json(SUV89).unwrap().vertical_curve.len(),
        11
    );

    // Load index 108 is 1000 kg: nominal load 0.5 m g, stiffness m g / (0.16 h).
    let t = TMsimpleTire::from_json(TMS).unwrap();
    assert_eq!(t.nominal_load, 0.5 * 1000. * 9.81);
    assert_eq!(t.maximum_load, 3.5 * t.nominal_load);
    assert_eq!(t.rolling_resistance, 0.015);
    assert_eq!(t.bottom_radius, 0.2095 + 0.01);
    assert_eq!(t.bottom_stiffness, 5. * t.stiffness[0]);
    let section = 0.3175 * ((0.4699 - 0.2095) / 0.3175);
    assert_eq!(t.stiffness[0], 1000. * 9.81 / (0.16 * section));
    assert_eq!(t.damping, (t.stiffness[0] * 37.6).sqrt());
    // The full description keeps its own tables and the default rolling resistance.
    let full = TMsimpleTire::from_json(VAN_FULL).unwrap();
    assert_eq!(full.nominal_load, 2599.65);
    assert_eq!(full.rolling_resistance, 0.015);
    assert_eq!(full.bottom_radius, 0.396);
    assert_eq!(full.longitudinal.peak, [2912.91, 5573.65]);
    // The spring curve [0,0], [0.03,2900], [0.06,6000] fits d1, d2 by least squares.
    let [d1, d2] = full.stiffness;
    let rms: f64 = [(0.03, 2900.), (0.06, 6000.)]
        .iter()
        .map(|&(x, y): &(f64, f64)| (d1 * x + d2 * x * x - y).powi(2))
        .sum();
    assert!(rms < 2e4, "{rms}");
    assert_eq!(TMsimpleTire::max_load(10_000), 136000. * 9.81);
    assert_eq!(TMsimpleTire::max_load(0), 45. * 9.81);

    // The TIR reader applies the file's units and the loader zeroing.
    let compiled_quirks = hmmwv02(true);
    let documented = hmmwv02(false);
    assert_eq!(compiled_quirks.unloaded_radius, documented.unloaded_radius);
    assert!(compiled_quirks.nominal_load > 1000.);
    assert_eq!(compiled_quirks.coefficients.QSY1, 0.);
    assert_eq!(documented.coefficients.QSY1, 0.008);
    assert_eq!(compiled_quirks.coefficients.PDX3, 0.);
    assert!(compiled_quirks.gamma_limit > 0.);
    assert_eq!(
        (compiled_quirks.pressure, compiled_quirks.nominal_pressure),
        (800000., 800000.)
    );
    // A mirrored tire flips the asymmetric terms once.
    let right = documented.mounted(Side::Right, 9.81);
    let left = documented.mounted(Side::Left, 9.81);
    assert_eq!(left.coefficients, documented.coefficients);
    assert_eq!(right.coefficients.PHY1, -documented.coefficients.PHY1);
    assert_eq!(right.mounted(Side::Right, 9.81), right);
    assert!(Pac02Tire::from_json(PAC02).is_none());
    let van = Pac02Tire::from_json(VAN02).unwrap();
    assert_eq!(van.use_mode, 3);
    assert_eq!(van.unloaded_radius, 0.376);
}

#[test]
fn tir_reader_follows_the_cpp_quirks() {
    let build = |tir: &str| Pac02Tire::from_tir(tir, 10., Vec3::new(1., 2., 1.), 0.8, true);
    let base = "[MODEL]\nPROPERTY_FILE_FORMAT = 'PAC2002'\nUSE_MODE = 4\n[DIMENSION]\n\
                UNLOADED_RADIUS = 0.3\nWIDTH = 0.2\n[VERTICAL]\nFNOMIN = 4000\n\
                VERTICAL_STIFFNESS = 200000\nVERTICAL_DAMPING = 100\n";
    let t = build(base).unwrap();
    assert_eq!(
        (t.unloaded_radius, t.use_mode, t.nominal_load),
        (0.3, 4, 4000.)
    );
    // Unit conversion of the dimension and the force.
    let mm = base.replace("[MODEL]", "[UNITS]\n LENGTH = 'mm'\n FORCE = 'kN'\n[MODEL]");
    let t = build(&mm).unwrap();
    assert!((t.unloaded_radius - 0.0003).abs() < 1e-18);
    assert!((t.nominal_load - 4.).abs() < 1e-12);
    // A trailing comment loses one more character: "0.3 $c" keeps "0.3".
    assert_eq!(
        build(&base.replace("0.3\n", "0.3 $ radius\n"))
            .unwrap()
            .unloaded_radius,
        0.3
    );
    assert_eq!(
        build(&base.replace("0.3\n", "0.35$c\n"))
            .unwrap()
            .unloaded_radius,
        0.3
    );
    // Unknown formats and unreadable numbers are rejected.
    assert!(build(&base.replace("PAC2002", "MF_62")).is_none());
    assert!(build(&base.replace("0.3\n", "abc\n")).is_none());
    assert!(build(&base.replace("4000", "0")).is_none());
}

#[test]
fn mounted_tires_apply_their_force_and_round_trip_checkpoints() {
    for (n, model) in models().iter().enumerate() {
        let (radius, mass) = (model.radius(), model.mass_properties().0);
        let mut w = world(model, Side::Left);
        let total = w.bodies()[0].mass();
        assert!((total - (10. + 18.8 + mass)).abs() < 1e-12, "{n}");
        let v = Vec3::new(4., 0.3, -0.05);
        pose(&mut w, radius - 0.03, 0.02, v, 4. / radius);
        let s = w.wheel_state(0).unwrap();
        assert!(s.force.z > 1000., "{n}: {:?}", s.force);
        assert!((s.depth - 0.03).abs() < 1e-3, "{n}");
        assert_eq!(w.wheel_state(0), Some(s));
        let k = w.handling_kinematics(0).unwrap();
        assert!(k.in_contact && k.loaded && k.effective_radius < radius);
        let saved = w.checkpoint().unwrap();
        w.step(1e-3).unwrap();
        let body = &w.bodies()[0];
        let force = s.force + Vec3::new(0., 0., -9.81 * total);
        assert!(
            ((body.velocity - v) * total - force * 1e-3).norm() < 1e-9,
            "{n}"
        );
        assert!(w.handling_bristles(0).is_some());
        let again = System::from_checkpoint(&saved).unwrap();
        assert_eq!(again.checkpoint().unwrap(), saved, "{n}");
        assert_eq!(again.handling_model(0), w.handling_model(0));
        let later = w.checkpoint().unwrap();
        assert_eq!(
            System::from_checkpoint(&later)
                .unwrap()
                .checkpoint()
                .unwrap(),
            later
        );
        // Leaving the road resets the bristles and the radius.
        pose(&mut w, radius + 0.1, 0., v, 4. / radius);
        w.step(1e-3).unwrap();
        assert_eq!(w.handling_bristles(0), Some([0.; 2]));
        let flight = w.handling_kinematics(0).unwrap();
        assert!(!flight.in_contact);
        assert_eq!(flight.effective_radius, radius);
        assert_eq!(w.wheel_state(0).unwrap().force, Vec3::ZERO);
    }
}

#[test]
fn invalid_mounts_leave_the_system_unchanged() {
    let model: HandlingModel = Pac89Tire::from_json(PAC89).unwrap().into();
    let mut w = world(&model, Side::Left);
    let saved = w.checkpoint().unwrap();
    let rim = WheelSpec::from_json(WHEEL).unwrap();
    let mut bad = Pac89Tire::from_json(PAC89).unwrap();
    bad.radius = f64::NAN;
    assert!(w.add_handling_wheel(0, rim, 0., bad, Side::Left).is_none());
    let mut bad = TMsimpleTire::from_json(TMS).unwrap();
    bad.nominal_load = 0.;
    assert!(w.add_handling_wheel(0, rim, 0., bad, Side::Left).is_none());
    assert!(w
        .add_handling_wheel(0, rim, f64::INFINITY, model.clone(), Side::Left)
        .is_none());
    assert!(w
        .add_handling_wheel(7, rim, 0., model.clone(), Side::Left)
        .is_none());
    // A fitted wheel takes no second tire.
    assert!(w.fit_handling(0, model, Side::Left).is_none());
    assert_eq!(w.checkpoint().unwrap(), saved);
    for bad in [
        TMS.replace("108,", "108.5,"),
        TMS.replace("108,", "-1,"),
        TMS.replace("0.8,", "0,"),
        TMS.replace("TMsimpleTire", "TMeasyTire"),
        PAC89.replace("a0\"", "a9x\""),
        PAC89.replace("\"Template\": \"Pac89Tire\"", "\"Template\": \"Pac02Tire\""),
    ] {
        assert!(HandlingModel::from_json(&bad).is_none(), "{bad}");
    }
    // Corrupt records are refused.
    let mut corrupt = saved.clone();
    let tag = corrupt.windows(4).position(|s| s == b"WH01").unwrap() + 4 + 4 + 4 + 8;
    assert_eq!(corrupt[tag], 0x80 | 1);
    corrupt[tag] = 0x80 | 3;
    let (payload, checksum) = corrupt.split_at_mut(saved.len() - 4);
    let mut crc = u32::MAX;
    for &b in payload.iter() {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = (crc >> 1) ^ if crc & 1 != 0 { 0xedb88320 } else { 0 };
        }
    }
    checksum.copy_from_slice(&(!crc).to_le_bytes());
    assert!(System::from_checkpoint(&corrupt).is_none());
}

// With an exactly zero vertical load the C++ keeps the contact and divides zero
// by zero in the force law. The documented behaviour is an unloaded wheel.
#[test]
fn exactly_zero_load_gives_no_force() {
    let json = r#"{"Name":"t","Type":"Tire","Template":"TMsimpleTire",
        "Design":{"Unloaded Radius [m]":0.5,"Mass [kg]":10,"Inertia [kg.m2]":[1,1,1],
                  "Width [m]":0.5,"Rim Radius [m]":0.25},
        "Parameters":{"Vertical":{"Nominal Vertical Force [N]":4000,
            "Vertical Tire Stiffness [N/m]":100000,"Vertical Tire Damping [Ns/m]":1000},
          "Longitudinal":{"Initial Slopes dFx/dsx [N]":[40000,80000],
            "Maximum Fx Load [N]":[4000,7000],"Sliding Fx Load [N]":[3000,5000]},
          "Lateral":{"Initial Slopes dFy/dsy [N]":[30000,60000],
            "Maximum Fy Load [N]":[3500,6000],"Sliding Fy Load [N]":[3000,5000]}}}"#;
    let tire = TMsimpleTire::from_json(json).unwrap();
    let mut w = System::new(Vec3::ZERO);
    let id = w.add_body(Body::new(10., Vec3::Z).unwrap());
    let rim = WheelSpec::from_json(WHEEL).unwrap();
    w.add_handling_wheel(id, rim, 0., tire, Side::Left).unwrap();
    // 100000 N/m * 0.0625 m = 6250 N is cancelled by 1000 N s/m * 6.25 m/s.
    pose(&mut w, 0.4375, 0., Vec3::new(3., 0., 6.25), 6.);
    let s = w.wheel_state(0).unwrap();
    assert_eq!((s.force, s.moment, s.depth), (Vec3::ZERO, Vec3::ZERO, 0.));
    w.step(1e-3).unwrap();
    assert_eq!(w.handling_bristles(0), Some([0.; 2]));
    // Slightly less sinking speed gives a small positive load and finite forces.
    pose(&mut w, 0.4375, 0., Vec3::new(3., 0.2, 6.), 6.);
    let s = w.wheel_state(0).unwrap();
    assert!(s.force.z > 0. && s.force.is_finite());
}

#[test]
fn tmsimple_curve_matches_the_closed_form() {
    let tire = TMsimpleTire::from_json(TMS).unwrap();
    let pn = tire.nominal_load;
    // At the nominal load the curve is K sin(B (1 - exp(-s / A))) along each axis.
    let [fx, fy] = tire.handling_force(0.1, 0., pn, 1.);
    let [ax, ay] = [
        (
            tire.longitudinal.peak[0],
            tire.longitudinal.slope[0],
            tire.longitudinal.sliding[0],
        ),
        (
            tire.lateral.peak[0],
            tire.lateral.slope[0],
            tire.lateral.sliding[0],
        ),
    ]
    .map(|(k, df0, fs)| {
        let b = std::f64::consts::PI - (fs / k).asin();
        k * (b * (1. - (-0.1 / (k * b / df0)).exp())).sin()
    });
    assert!((fx - ax).abs() < 1e-9 && fy == 0.);
    let [gx, gy] = tire.handling_force(0., 0.1, pn, 1.);
    assert!((gy - ay).abs() < 1e-9 && gx.abs() < 1e-12);
    // The friction scale is linear, the load saturates at the maximum load.
    let [hx, _] = tire.handling_force(0.1, 0., pn, 0.5);
    assert!((hx - 0.5 * fx).abs() < 1e-9);
    let top = tire.handling_force(0.1, 0.05, tire.maximum_load, 1.);
    assert_eq!(
        top,
        tire.handling_force(0.1, 0.05, 10. * tire.maximum_load, 1.)
    );
    // Zero slip gives zero force whatever the direction (the C++ gives NaN).
    assert_eq!(tire.handling_force(0., 0., pn, 1.), [0., 0.]);
}

#[test]
fn pac89_pure_slip_is_odd_and_scaled_by_friction() {
    let tire = Pac89Tire::from_json(PAC89).unwrap();
    let fz = 5000.;
    let plus = tire.pure_slip(fz, 8., 4., 0., 1.);
    let minus = tire.pure_slip(fz, -8., -4., 0., 1.);
    // Fx is odd in the slip ratio, Fy and Mz are odd in the slip angle.
    assert!((plus[0] + minus[0]).abs() < 1e-9 * plus[0].abs());
    assert!((plus[1] + minus[1]).abs() < 1e-9 * plus[1].abs());
    assert!(plus[0] > 0. && plus[1] > 0.);
    let half = tire.pure_slip(fz, 8., 4., 0., 0.5);
    assert!((half[0] - 0.5 * plus[0]).abs() < 1e-9 && (half[1] - 0.5 * plus[1]).abs() < 1e-9);
    // Without slip nothing but the vertical shifts act.
    let zero = tire.pure_slip(fz, 0., 0., 0., 1.);
    assert!(zero[0].abs() < 1e-12 && zero[1].abs() < 1e-12);
}
