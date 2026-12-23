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

#[test]
fn pair_offset_follows_its_ramp() {
    let mut m = model();
    m.add_link(TemperatureLink::Pair {
        a: 2,
        b: 9,
        offset: -3.,
        rate: 0.25,
    })
    .unwrap();
    for step in 1..=3 {
        m.step_euler_implicit(10., ImplicitSettings::default())
            .unwrap();
        let t = m.temperatures();
        let target = -3. + 0.25 * 10. * step as f64;
        assert!(
            (t[2] - t[9] - target).abs() < 1e-9,
            "{} vs {target}",
            t[2] - t[9]
        );
        assert!(m.link_violation(3, false).unwrap().abs() < 1e-9);
        // The class reports T(a) − T(b) + offset.
        assert!((m.link_violation(3, true).unwrap() - 2. * target).abs() < 1e-9);
    }
}

#[test]
fn multipliers_restart_each_step() {
    // A bar held at 350 K and 250 K at its ends reaches its steady state;
    // each further step still solves once, because the multipliers restart
    // from zero (L.setZero in OnAdvance) and the residual of the held nodes
    // is their whole reaction.
    let b = VolumeBox::new(
        Cells::Hexahedra,
        Frame::IDENTITY,
        [4, 1, 1],
        [0.8, 0.2, 0.2],
    )
    .unwrap();
    let mut m = ThermalModel::new(ThermalMaterial::linear(45., 480., 7800.).unwrap());
    b.add_to(&mut m).unwrap();
    for n in 0..m.node_count() {
        m.set_temperature(n, 300.).unwrap();
    }
    let (first, last) = (0, m.node_count() - 1);
    m.add_link(TemperatureLink::Node {
        node: first,
        offset: 350.,
        rate: 0.,
    })
    .unwrap();
    m.add_link(TemperatureLink::Node {
        node: last,
        offset: 250.,
        rate: 0.,
    })
    .unwrap();
    let settings = ImplicitSettings {
        max_iterations: 10,
        state_tolerance: 1e-6,
        ..ImplicitSettings::default()
    };
    for _ in 0..20 {
        m.step_euler_implicit(1e6, settings).unwrap();
    }
    let held = (m.link_reaction(0).unwrap(), m.link_reaction(1).unwrap());
    // Steady conduction: the heat in at the hot end leaves at the cold end.
    assert!(
        held.0 > 0. && (held.0 + held.1).abs() < 1e-9 * held.0,
        "{held:?}"
    );
    let report = m.step_euler_implicit(1e6, settings).unwrap();
    assert_eq!(
        report,
        NewtonReport {
            iterations: 1,
            converged: true
        }
    );
    assert!((m.link_reaction(0).unwrap() - held.0).abs() < 1e-9 * held.0);
}

#[test]
fn a_chain_of_links_stays_within_the_factor_limit() {
    // 2,000 nodes held by one link and a chain of 1,999 pairs: link rows
    // placed after all temperatures would fill past the factor limit.
    let b = VolumeBox::new(
        Cells::Hexahedra,
        Frame::IDENTITY,
        [124, 3, 3],
        [12.4, 0.3, 0.3],
    )
    .unwrap();
    let mut m = ThermalModel::new(ThermalMaterial::linear(45., 480., 7800.).unwrap());
    b.add_to(&mut m).unwrap();
    assert_eq!(m.node_count(), 2000);
    for n in 0..2000 {
        m.set_temperature(n, 300.).unwrap();
    }
    m.add_link(TemperatureLink::Node {
        node: 0,
        offset: 320.,
        rate: 0.,
    })
    .unwrap();
    for n in 1..2000 {
        m.add_link(TemperatureLink::Pair {
            a: n,
            b: n - 1,
            offset: 0.01,
            rate: 0.,
        })
        .unwrap();
    }
    let settings = ImplicitSettings {
        max_iterations: 2,
        state_tolerance: 1e-6,
        ..ImplicitSettings::default()
    };
    m.step_euler_implicit(10., settings).unwrap();
    // The convergence test admits dt |C| < 1e-6, so |C| < 1e-7 K for each
    // link (the chain adds them up along the nodes).
    for l in 0..2000 {
        let c = m.link_violation(l, false).unwrap();
        assert!(c.abs() < 1e-7, "{l}: {c}");
    }
    assert!((m.temperatures()[1999] - 339.99).abs() < 2000. * 1e-7);
}
