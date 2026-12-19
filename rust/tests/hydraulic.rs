//! Numerical references from g++ 14.2, C++17, -O2. Compiled the original
//! ChHydraulicCircuit.cpp (blob ab2e2bef) with the constructors and both
//! EvaluatePressureRates definitions extracted from ChHydraulicActuator.cpp
//! (ab3a0938). The standalone driver supplied vector storage, indexing,
//! segment extraction, pi constants and minimal class declarations.
//! Both C++ actuators returned the same first two pressure rates throughout.

use chrono_rs::hydraulic::{Actuator, State};

struct Case {
    state: State,
    stroke: f64,
    speed: f64,
    command: f64,
    force: f64,
    spool_rate: f64,
    flows: [f64; 2],
    throttle_flow: f64,
    pressure_rate: [f64; 3],
}

const CASES: [Case; 8] = [
    // Closed valve at the default chamber pressures.
    Case {
        state: State {
            spool: 0.,
            pressure: [3.3e6, 4.4e6, 3.3e6],
        },
        stroke: 0.,
        speed: 0.,
        command: 0.4,
        force: -1295.9069696057886,
        spool_rate: 87.96459430051421,
        flows: [0.0, 0.0],
        throttle_flow: 0.0,
        pressure_rate: [0.0, 0.0, 0.0],
    },
    // Moving piston inside the spool dead zone.
    Case {
        state: State {
            spool: 5e-7,
            pressure: [3.3e6, 4.4e6, 3.4e6],
        },
        stroke: 0.03,
        speed: -0.2,
        command: -0.3,
        force: 18704.09303039421,
        spool_rate: -65.97355568112853,
        flows: [0.0, 0.0],
        throttle_flow: 0.00024534256774426584,
        pressure_rate: [1166014976.5175936, -887135873.8879497, -710314324.6794031],
    },
    // Positive dead-zone boundary, linear flow, piston-side end damper.
    Case {
        state: State {
            spool: 1e-6,
            pressure: [7.5e6, 0.2e6, 7.4e6],
        },
        stroke: -0.145,
        speed: -0.05,
        command: 0.2,
        force: 72136.22474396112,
        spool_rate: 43.98207723877135,
        flows: [4.780914437337575e-11, 4.780914437337575e-11],
        throttle_flow: -0.00024534256774426584,
        pressure_rate: [1014154516.0404181, -143815881.49336562, 710314463.0961499],
    },
    // Negative dead-zone boundary, linear flow, rod-side end damper.
    Case {
        state: State {
            spool: -1e-6,
            pressure: [0.2e6, 7.7e6, 0.4e6],
        },
        stroke: 0.146,
        speed: 0.07,
        command: -0.2,
        force: -77640.84366683106,
        spool_rate: -43.98207723877135,
        flows: [-4.780914437337575e-11, 4.780914437337575e-11],
        throttle_flow: 0.0004906851354885317,
        pressure_rate: [-277183568.5795982, 484668012.07959336, -1420628787.7755527],
    },
    // Turbulent extension with throttle feeding the piston chamber.
    Case {
        state: State {
            spool: 0.75,
            pressure: [3.3e6, 4.4e6, 5.3e6],
        },
        stroke: 0.02,
        speed: 0.1,
        command: 1.,
        force: -11295.906969605789,
        spool_rate: 54.97787143782138,
        flows: [0.00033252282413607137, 0.00033252282413607137],
        throttle_flow: 0.0015516826421320784,
        pressure_rate: [-205704590.3315653, 78248525.90048091, -3529704163.277379],
    },
    // Turbulent retraction with reversed throttle flow.
    Case {
        state: State {
            spool: -0.8,
            pressure: [5.1e6, 2.9e6, 1.1e6],
        },
        stroke: -0.02,
        speed: -0.1,
        command: -1.,
        force: 23848.533116105507,
        spool_rate: -43.98229715025709,
        flows: [-0.00038247315498700607, -0.0003708214818865966],
        throttle_flow: -0.002194410637002103,
        pressure_rate: [175027286.79354393, -33661687.147904955, 5245910486.436296],
    },
    // Pump overpressure and below-tank pressure, positive spool.
    Case {
        state: State {
            spool: 0.5,
            pressure: [8e6, 0.05e6, 7.8e6],
        },
        stroke: 0.1,
        speed: 0.,
        command: -0.5,
        force: 40009.16419117027,
        spool_rate: -219.9114857512855,
        flows: [-6.761234037828134e-05, -1.1952286093343938e-05],
        throttle_flow: -0.0004906851354885317,
        pressure_rate: [-61026487.133367375, 16655932.515929133, 1224877808.6573546],
    },
    // Below-tank pressure and pump overpressure, negative spool.
    Case {
        state: State {
            spool: -0.6,
            pressure: [0.05e6, 8.6e6, 0.1e6],
        },
        stroke: -0.1,
        speed: 0.,
        command: 0.6,
        force: -34702.81784971626,
        spool_rate: 263.8937829015426,
        flows: [1.4342743312012723e-05, 0.00012828539611796372],
        throttle_flow: 0.00012267128387213292,
        pressure_rate: [35344633.00182565, -99807361.06901453, -313632138.27481234],
    },
];

fn check(case: usize, field: &str, actual: f64, expected: f64) {
    // A relative comparison also resolves the 4.78e-11 m³/s flows at
    // the spool threshold. A shut valve must give exactly zero.
    assert!(
        (actual - expected).abs() <= 2e-12 * expected.abs(),
        "case {case} {field}: got {actual:e}, expected {expected:e}"
    );
}

fn compare(actuator: Actuator) {
    let throttled = actuator.throttle.is_some();
    for (i, c) in CASES.iter().enumerate() {
        let r = actuator
            .evaluate(c.state, c.stroke, c.speed, c.command)
            .unwrap();
        check(i, "force", r.force, c.force);
        check(i, "spool rate", r.rate.spool, c.spool_rate);
        check(i, "piston flow", r.flows[0], c.flows[0]);
        check(i, "rod flow", r.flows[1], c.flows[1]);
        check(
            i,
            "piston pressure rate",
            r.rate.pressure[0],
            c.pressure_rate[0],
        );
        check(
            i,
            "rod pressure rate",
            r.rate.pressure[1],
            c.pressure_rate[1],
        );
        check(
            i,
            "throttle flow",
            r.throttle_flow,
            if throttled { c.throttle_flow } else { 0. },
        );
        check(
            i,
            "third pressure rate",
            r.rate.pressure[2],
            if throttled { c.pressure_rate[2] } else { 0. },
        );
    }
}

#[test]
fn two_pressure_actuator_matches_chrono_cpp() {
    compare(Actuator {
        throttle: None,
        ..Actuator::default()
    });
}

#[test]
fn three_pressure_actuator_matches_chrono_cpp() {
    compare(Actuator {
        throttle: Some(Default::default()),
        ..Actuator::default()
    });
}
