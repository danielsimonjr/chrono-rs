//! Replays field-links.csv: ChLinkField and ChLinkFieldField on the
//! temperature field of a ChFEModelThermal built by ChBuilderVolumeBox,
//! six EULER_IMPLICIT steps, through `chrono_rs::field::thermal_model`.
//!
//! Tolerances, declared before the comparison:
//! - temperatures: 1e-11 of the largest change from 300 K, as in
//!   field_builder.rs;
//! - reactions: 1e-12 of the largest reaction (the multipliers come from
//!   one saddle-point solve, whose pivots differ from the sparse LU of the
//!   class);
//! - violations: 1e-11 K (the constrained nodes meet targets near 300 K to
//!   rounding).
//!
//! The class reports GetReactionOnNode of ChLinkField as −react and the
//! violation of ChLinkFieldField with + offset; the replay checks both
//! against `link_reaction` and `link_violation(_, true)`.
use chrono_rs::{
    constrained_hht::ImplicitSettings,
    field::{
        builder::{Cells, VolumeBox},
        heat::{HeatLoad, ThermalMaterial},
        model::NewtonReport,
        thermal_model::{ElementLoad, TemperatureLink, ThermalModel},
    },
    math::Frame,
};

const TEMPERATURE: f64 = 1e-11;
const REACTION: f64 = 1e-12;
const VIOLATION: f64 = 1e-11;

fn model() -> ThermalModel {
    let b = VolumeBox::new(
        Cells::Hexahedra,
        Frame::IDENTITY,
        [2, 1, 1],
        [0.4, 0.2, 0.2],
    )
    .unwrap();
    let mut m = ThermalModel::new(ThermalMaterial::linear(45., 480., 7800.).unwrap());
    b.add_to(&mut m).unwrap();
    for n in 0..m.node_count() {
        m.set_temperature(n, 300.).unwrap();
    }
    for &f in &b.faces[1] {
        m.add_element_load(ElementLoad::Face {
            element: f.element,
            face: f.face,
            load: HeatLoad::Flux(1500.),
            order: 2,
            compiled_quirks: false,
        })
        .unwrap();
    }
    m.add_link(TemperatureLink::Node {
        node: 0,
        offset: 320.,
        rate: 0.5,
    })
    .unwrap();
    m.add_link(TemperatureLink::Node {
        node: 11,
        offset: 290.,
        rate: 0.,
    })
    .unwrap();
    m.add_link(TemperatureLink::Pair {
        a: 5,
        b: 6,
        offset: 4.,
        rate: 0.,
    })
    .unwrap();
    m
}

#[test]
fn replays_temperature_links() {
    let rows: Vec<Vec<f64>> = include_str!("field-links.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 7);
    let scale = rows
        .iter()
        .flat_map(|r| r[4..16].iter().map(|t| (t - 300.).abs()))
        .fold(f64::MIN_POSITIVE, f64::max);
    let force = rows
        .iter()
        .flat_map(|r| r[16..19].iter().map(|f| f.abs()))
        .fold(f64::MIN_POSITIVE, f64::max);
    let settings = ImplicitSettings {
        max_iterations: 10,
        state_tolerance: 1e-6,
        ..ImplicitSettings::default()
    };
    let mut m = model();
    let mut worst = [0f64; 3];
    for r in &rows {
        if r[0] > 0. {
            let report = m.step_euler_implicit(10., settings).unwrap();
            assert_eq!(
                report,
                NewtonReport {
                    iterations: r[2] as usize,
                    converged: r[3] == 1.
                }
            );
        }
        assert!((m.time() - r[1]).abs() < 1e-12);
        for (t, e) in m.temperatures().iter().zip(&r[4..16]) {
            let err = (t - e).abs() / scale;
            worst[0] = worst[0].max(err);
            assert!(err <= TEMPERATURE, "step {}: {t} vs {e}", r[0]);
        }
        let react: Vec<f64> = (0..3).map(|l| m.link_reaction(l).unwrap()).collect();
        // react, then GetReactionOnNode (−react), GetReactionOnNode1 and 2.
        let reported = [react[0], react[1], react[2], -react[0], react[2], -react[2]];
        for (f, e) in reported.iter().zip(&r[16..22]) {
            let err = (f - e).abs() / force;
            worst[1] = worst[1].max(err);
            assert!(err <= REACTION, "step {}: {f} vs {e}", r[0]);
        }
        for (l, e) in r[22..25].iter().enumerate() {
            let err = (m.link_violation(l, true).unwrap() - e).abs();
            worst[2] = worst[2].max(err);
            assert!(err <= VIOLATION, "step {} link {l}: {e}", r[0]);
        }
        if r[0] > 0. {
            for l in 0..3 {
                assert!(m.link_violation(l, false).unwrap().abs() <= VIOLATION);
            }
        }
    }
    println!(
        "field-links: largest error {:e} of the largest change in temperatures, {:e} of the largest reaction, {:e} K in violations",
        worst[0], worst[1], worst[2]
    );
}

#[test]
fn rejected_links_leave_the_model_unchanged() {
    let mut m = model();
    m.set_fixed(3, true).unwrap();
    let before = format!("{m:?}");
    let bad = [
        TemperatureLink::Node {
            node: 12,
            offset: 0.,
            rate: 0.,
        },
        TemperatureLink::Node {
            node: 3,
            offset: 0.,
            rate: 0.,
        },
        TemperatureLink::Node {
            node: 1,
            offset: f64::NAN,
            rate: 0.,
        },
        TemperatureLink::Node {
            node: 1,
            offset: 0.,
            rate: f64::INFINITY,
        },
        TemperatureLink::Pair {
            a: 2,
            b: 2,
            offset: 0.,
            rate: 0.,
        },
        TemperatureLink::Pair {
            a: 2,
            b: 3,
            offset: 0.,
            rate: 0.,
        },
    ];
    for l in bad {
        assert!(m.add_link(l).is_err(), "{l:?}");
    }
    // A linked node cannot be fixed.
    assert!(m.set_fixed(0, true).is_err());
    assert_eq!(format!("{m:?}"), before);
    assert_eq!(m.link_reaction(3), None);
    assert_eq!(m.link_violation(3, false), None);
}
