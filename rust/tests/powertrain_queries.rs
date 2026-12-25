//! The queries of the engine and transmission classes of Chrono::Vehicle
//! against the compiled classes (src/tests/rust/powertrain-queries.sh,
//! powertrain-queries.csv): GetTemplateName, HasTorqueConverter, HasClutch,
//! the parameters of each class, then per step of 10 ms GetMotorSpeed,
//! GetOutputMotorshaftTorque, the chassis reaction torques, the torque
//! converter queries, GetOutputDriveshaftTorque, GetOutputMotorshaftSpeed,
//! the gear and its ratio.
//!
//! Pairs: 0 HMMWV EngineShafts + AutomaticTransmissionShafts, 1 Sedan
//! EngineShafts + ManualTransmissionShafts (shifts and clutch), 2 HMMWV
//! EngineSimpleMap + AutomaticTransmissionSimpleMap, 3 HMMWV EngineSimple +
//! AutomaticTransmissionSimpleCVT, each through throttle ramps, a driveshaft
//! speed ramp that changes sign, neutral and reverse.
//!
//! Tolerances, declared before the comparison: parameters 1e-12 relative;
//! the algebraic simple classes 1e-12 relative to max(1, |value|) (closed
//! form; measured 2.3e-16); the shaft
//! classes 5e-11 relative to max(1, |value|) (SPARSE_QR in C++, ChSolverPSOR
//! here; measured 6.8e-12), gears exact. The shaft pairs step with
//! [ShaftPowertrainAssembly::advance], which applies the engine and
//! converter torques of the last step as the compiled ChSystem does, and
//! the clutch takes the decisions of a linear solver (SPARSE_QR).
use chrono_rs::{
    coupled::Couplings,
    math::Vec3,
    physics::{Body, System},
    powertrain::{
        ConfiguredPowertrain, DriveMode, EngineModel, PowertrainQueries, ShaftPowertrainAssembly,
        ShaftPowertrainSpec, ShaftTorques,
    },
    shaft::checkpoint::Train,
};

macro_rules! vehicle {
    ($path:literal) => {
        include_str!(concat!("../../data/vehicle/", $path))
    };
}

const PAIRS: [(&str, &str); 4] = [
    (
        vehicle!("hmmwv/powertrain/HMMWV_EngineShafts.json"),
        vehicle!("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"),
    ),
    (
        vehicle!("sedan/powertrain/Sedan_EngineShafts.json"),
        vehicle!("sedan/powertrain/Sedan_ManualTransmissionShafts.json"),
    ),
    (
        vehicle!("hmmwv/powertrain/HMMWV_EngineSimpleMap.json"),
        vehicle!("hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.json"),
    ),
    (
        vehicle!("hmmwv/powertrain/HMMWV_EngineSimple.json"),
        vehicle!("hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleCVT.json"),
    ),
];
const DT: f64 = 0.01;
const PARAMETER: f64 = 1e-12;
const SIMPLE: f64 = 1e-12;
const SHAFTS: f64 = 5e-11;

fn rows(kind: &str) -> Vec<Vec<String>> {
    include_str!("powertrain-queries.csv")
        .lines()
        .map(|l| l.split(',').map(str::to_owned).collect::<Vec<_>>())
        .filter(|r| r[0] == kind)
        .collect()
}

fn num(v: &str) -> f64 {
    v.parse().unwrap()
}

fn close(actual: f64, expected: f64, tolerance: f64, what: &str) -> f64 {
    let error = (actual - expected).abs() / expected.abs().max(1.);
    assert!(error <= tolerance, "{what}: {actual} vs {expected}");
    error
}

fn push_map(out: &mut Vec<f64>, map: &[[f64; 2]]) {
    out.push(map.len() as f64);
    out.extend(map.iter().flatten());
}

/// The parameter columns of record 0 after the two flags, from the Rust spec.
fn parameters(pair: usize) -> (String, String, i32, i32, Vec<f64>) {
    let (engine, transmission) = PAIRS[pair];
    let mut p = Vec::new();
    if pair < 2 {
        let spec = ShaftPowertrainSpec::from_json(engine, transmission).unwrap();
        let (e, t) = spec.templates();
        p.extend(spec.engine_inertias());
        for map in spec.engine_maps() {
            push_map(&mut p, map);
        }
        p.extend(spec.transmission_inertias());
        let (forward, reverse) = spec.gear_ratios();
        let ratios = |p: &mut Vec<f64>| {
            p.push(reverse);
            p.push(forward.len() as f64);
            p.extend(forward);
        };
        if let Some([up, down]) = spec.shift_rpm() {
            p.extend([up, down, spec.gear_shift_latency().unwrap()]);
            ratios(&mut p);
            for map in spec.converter_maps().unwrap() {
                push_map(&mut p, map);
            }
            assert!(spec.clutch_torque_limit().is_none());
        } else {
            p.push(spec.clutch_torque_limit().unwrap());
            ratios(&mut p);
            assert!(spec.gear_shift_latency().is_none() && spec.converter_maps().is_none());
        }
        let flag = |f: Option<bool>| f.map_or(-1, i32::from);
        return (
            e.template_name().into(),
            t.template_name().into(),
            flag(t.has_torque_converter()),
            flag(t.has_clutch()),
            p,
        );
    }
    let power = ConfiguredPowertrain::from_json(engine, transmission).unwrap();
    match power.engine() {
        EngineModel::Simple(s) => p.extend([s.max_torque(), s.max_power(), s.max_speed()]),
        EngineModel::Map(m) => {
            p.push(m.max_engine_speed());
            for map in m.torque_maps() {
                push_map(&mut p, map);
            }
        }
    }
    let t = power.transmission();
    match t.cvt() {
        Some(cvt) => {
            p.push(cvt.efficiency());
            push_map(&mut p, &cvt.ratio_map());
        }
        None => {
            let (forward, reverse) = t.gear_ratios();
            p.push(reverse);
            p.push(forward.len() as f64);
            p.extend(forward);
        }
    }
    let tt = t.template();
    (
        power.engine().template().template_name().into(),
        tt.template_name().into(),
        tt.has_torque_converter().map_or(-1, i32::from),
        tt.has_clutch().map_or(-1, i32::from),
        p,
    )
}

#[test]
fn templates_flags_and_parameters_match_the_compiled_classes() {
    let records = rows("0");
    assert_eq!(records.len(), 4);
    for r in &records {
        let pair: usize = r[1].parse().unwrap();
        let (engine, transmission, tc, clutch, p) = parameters(pair);
        assert_eq!(engine, r[2]);
        assert_eq!(transmission, r[3]);
        assert_eq!(tc, r[4].parse::<i32>().unwrap(), "pair {pair}");
        assert_eq!(clutch, r[5].parse::<i32>().unwrap(), "pair {pair}");
        assert_eq!(p.len(), r.len() - 6, "pair {pair} parameter count");
        let listed = if pair < 2 {
            ShaftPowertrainSpec::from_json(PAIRS[pair].0, PAIRS[pair].1)
                .unwrap()
                .parameters()
        } else {
            ConfiguredPowertrain::from_json(PAIRS[pair].0, PAIRS[pair].1)
                .unwrap()
                .parameters()
        };
        assert_eq!(listed, p, "pair {pair} parameters()");
        for (k, (a, e)) in p.iter().zip(&r[6..]).enumerate() {
            close(*a, num(e), PARAMETER, &format!("pair {pair} parameter {k}"));
        }
    }
}

/// The values of a step row after the inputs: gear, ratio, then the queries.
fn values(q: &PowertrainQueries) -> [f64; 13] {
    [
        f64::from(q.gear),
        q.gear_ratio,
        q.motor_speed,
        q.motorshaft_torque,
        q.engine_reaction_torque,
        q.converter.slippage,
        q.converter.input_torque,
        q.converter.output_torque,
        q.converter.output_speed,
        q.driveshaft_torque,
        q.motorshaft_speed,
        q.transmission_reaction_torque,
        0.,
    ]
}

fn mode(code: f64) -> DriveMode {
    match code as i32 {
        1 => DriveMode::Neutral,
        2 => DriveMode::Reverse,
        _ => DriveMode::Forward,
    }
}

struct Shafts {
    world: System,
    train: Train,
    links: Couplings,
    power: ShaftPowertrainAssembly,
    mode: DriveMode,
}

impl Shafts {
    fn new(pair: usize) -> Self {
        let mut world = System::new(Vec3::ZERO);
        // The generator solves with SPARSE_QR, which has no Rust counterpart; the
        // ChSolverPSOR of a ChSystemNSC comes closest (Psor: 3.3e-9).
        world.joint_solver = chrono_rs::joints::Solver::ChronoPsor;
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        body.fixed = true;
        world.add_body(body);
        let mut train = Train::default();
        let mut links = Couplings::default();
        let spec = ShaftPowertrainSpec::from_json(PAIRS[pair].0, PAIRS[pair].1).unwrap();
        let power = spec
            .install_assembly(&world, &mut train, &mut links, 0)
            .unwrap();
        // SPARSE_QR is a linear solver: ChShaftsClutch takes its stick/slip decisions.
        if let Some(clutch) = power.clutch {
            assert!(train.set_linear_clutch(clutch, true));
        }
        Self {
            world,
            train,
            links,
            power,
            mode: DriveMode::Forward,
        }
    }

    /// One row: drive mode or manual shift, Synchronize, the step.
    fn step(&mut self, r: &[f64], previous_gear: Option<i32>) -> PowertrainQueries {
        let (throttle, clutch, speed, code) = (r[4], r[5], r[6], r[7]);
        let gear = if code < 0. {
            previous_gear
        } else {
            let m = mode(code);
            if m != self.mode {
                self.power.select_drive_mode(&mut self.train, m).unwrap();
                self.mode = m;
            }
            None
        };
        let torques = self.power.element_torques(&self.train).unwrap();
        self.power
            .synchronize(&mut self.train, throttle, clutch, gear, speed)
            .unwrap();
        self.power
            .advance(
                &mut self.world,
                &mut self.train,
                &mut self.links,
                DT,
                torques,
            )
            .unwrap();
        self.power.queries(&self.train, &self.links).unwrap()
    }
}

/// The manual gear of each step: the compiled shifts happen before
/// Synchronize at the steps of the schedule in powertrain-queries.sh.
fn manual_gear(step: usize, gear: i32) -> i32 {
    match step {
        85 | 120 => gear + 1,
        175 | 200 => gear - 1,
        _ => gear,
    }
}

fn replay(pair: usize) -> Vec<f64> {
    let records: Vec<Vec<f64>> = rows("1")
        .into_iter()
        .filter(|r| r[1] == pair.to_string())
        .map(|r| r.iter().map(|v| num(v)).collect())
        .collect();
    assert_eq!(records.len(), 260);
    let mut worst = vec![0.; 13];
    let tolerance = if pair < 2 { SHAFTS } else { SIMPLE };
    let mut shafts = (pair < 2).then(|| Shafts::new(pair));
    let mut simple =
        (pair >= 2).then(|| ConfiguredPowertrain::from_json(PAIRS[pair].0, PAIRS[pair].1).unwrap());
    let mut gear = 1;
    for (i, r) in records.iter().enumerate() {
        assert_eq!(r[2], i as f64);
        let q = if let Some(s) = shafts.as_mut() {
            if r[7] < 0. {
                gear = manual_gear(i, gear);
            }
            s.step(r, Some(gear))
        } else {
            let p = simple.as_mut().unwrap();
            p.synchronize(r[6], r[4], mode(r[7])).unwrap();
            let q = p.queries();
            p.advance(DT).unwrap();
            assert_eq!(
                p.queries(),
                q,
                "Advance of the simple classes changes nothing"
            );
            q
        };
        let v = values(&q);
        assert_eq!(v[0], r[8], "pair {pair} gear at step {i}");
        for k in 1..12 {
            let error = close(
                v[k],
                r[8 + k],
                tolerance,
                &format!("pair {pair} column {k} step {i}"),
            );
            worst[k] = f64::max(worst[k], error);
        }
    }
    worst
}

#[test]
fn shaft_classes_match_the_compiled_steps() {
    for pair in 0..2 {
        eprintln!("pair {pair} worst {:?}", replay(pair));
    }
}

#[test]
fn simple_classes_match_the_compiled_updates() {
    for pair in 2..4 {
        eprintln!("pair {pair} worst {:?}", replay(pair));
    }
}

#[test]
fn rejected_calls_leave_the_powertrains_unchanged() {
    let mut s = Shafts::new(0);
    let row = [1., 0., 0., 0., 0.5, 0., 10., 0.];
    s.step(&row, None);
    let (train, links) = (format!("{:?}", s.train), s.links.clone());
    let torques = s.power.element_torques(&s.train).unwrap();
    for bad in [
        ShaftTorques {
            engine: f64::NAN,
            ..torques
        },
        ShaftTorques {
            converter: [0., f64::INFINITY, 0.],
            ..torques
        },
    ] {
        assert!(s
            .power
            .advance(&mut s.world, &mut s.train, &mut s.links, DT, bad)
            .is_err());
        assert_eq!(format!("{:?}", s.train), train);
        assert_eq!(s.links, links);
    }
    // IDs that do not match the train.
    let mut other = s.power;
    other.engine_motor += 100;
    other.transmission += 100;
    assert!(other.queries(&s.train, &s.links).is_none());
    assert!(other.element_torques(&s.train).is_none());
    assert!(other
        .advance(&mut s.world, &mut s.train, &mut s.links, DT, torques)
        .is_err());
    assert_eq!(format!("{:?}", s.train), train);
    let mut simple = ConfiguredPowertrain::from_json(PAIRS[2].0, PAIRS[2].1).unwrap();
    simple.synchronize(10., 0.5, DriveMode::Forward).unwrap();
    let q = simple.queries();
    for step in [0., -1., f64::NAN] {
        assert!(simple.advance(step).is_none());
    }
    assert!(simple
        .synchronize(f64::NAN, 0.5, DriveMode::Forward)
        .is_none());
    assert!(simple.synchronize(10., 1.5, DriveMode::Forward).is_none());
    assert_eq!(simple.queries(), q);
}
