//! Replays field-faces.csv: ChLoaderHeatFlux, ChLoaderHeatConvection and
//! ChLoaderHeatRadiation on the six ChFieldHexahedron8Face of a distorted
//! ChFieldElementHexahedron8 (shape functions, ComputeJ, ComputeNormal and
//! face nodes), ChLoaderHeatVolumetricSource on the hexahedron, and a
//! ChFEModelThermal mesh with face loads on hexahedra and on the
//! tetrahedron and a volumetric source in a ChLoadContainer, advanced by
//! ChTimestepperEulerImplicit, through `chrono_rs::field::heat` and
//! `chrono_rs::field::thermal_model`.
//!
//! The compiled radiation law is −ε σ (T − T_env)⁴, the compiled Jacobian
//! of face 3 of a tetrahedron uses the edges of face 2, and the compiled
//! ChLoad scatter shifts the heat of a face past a fixed node onto the
//! wrong nodes (ChLoad.cpp:143-150), so the replay sets `compiled_quirks`;
//! field_heat.rs and the last test here check the documented defaults.
//!
//! Tolerances, declared before the comparison:
//! - element loads: 1e-13 of the largest |Q| of the row, sums of a few
//!   products of the flux, the shape functions and det J;
//! - shape functions, normals: 1e-15 absolute; face Jacobians: 1e-15 of
//!   their value;
//! - model temperatures: 1e-12 of the largest temperature, changes from
//!   300 K 1e-11 of the largest change, heat residuals 1e-12 of
//!   k · 100 K · 1 m (as field_thermo_model.rs); iteration counts exactly.
use chrono_rs::{
    constrained_hht::ImplicitSettings,
    field::{
        deformation::FieldElement,
        heat::{
            hexa_face_jacobian, hexa_face_load, hexa_face_nodes, hexa_face_normal, hexa_face_shape,
            volume_source, HeatLoad, ThermalMaterial,
        },
        model::NewtonReport,
        thermal_model::{ElementLoad, ThermalModel},
    },
    math::Vec3,
};

const LOAD: f64 = 1e-13;
const EXACT: f64 = 1e-15;
const POSITION: f64 = 1e-12;
const STATE: f64 = 1e-11;

const HEX: [[f64; 3]; 8] = [
    [0., 0., 0.],
    [1.2, 0.1, -0.05],
    [1.3, 0.9, 0.1],
    [-0.1, 1.1, 0.05],
    [0.05, -0.1, 0.8],
    [1.1, 0.05, 1.0],
    [1.25, 1.0, 0.95],
    [0.1, 0.95, 1.1],
];
const TEMPS: [f64; 8] = [300., 420., 350., 280., 390., 310., 460., 330.];

fn rows(kind: f64) -> Vec<Vec<f64>> {
    include_str!("field-faces.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == kind)
        .collect()
}

fn load(kind: f64, a: f64, b: f64) -> HeatLoad {
    match kind {
        1. => HeatLoad::Flux(a),
        2. => HeatLoad::Convection {
            coefficient: a,
            fluid: b,
        },
        _ => HeatLoad::Radiation {
            emissivity: a,
            environment: b,
        },
    }
}

#[test]
fn hexahedron_faces() {
    let nodes = HEX.map(|p| Vec3::new(p[0], p[1], p[2]));
    let rows = rows(1.);
    assert_eq!(rows.len(), 6 * 3 * 4);
    let mut worst = 0f64;
    for row in &rows {
        assert_eq!(row.len(), 22);
        let face = row[1] as usize;
        let what = format!("face {face} loader {} order {}", row[2], row[3]);
        let q = hexa_face_load(
            &nodes,
            &TEMPS,
            face,
            load(row[2], row[4], row[5]),
            row[3] as usize,
            true,
        )
        .unwrap();
        let scale = row[6..10]
            .iter()
            .fold(f64::MIN_POSITIVE, |a, x| a.max(x.abs()));
        for i in 0..4 {
            let e = (q[i] - row[6 + i]).abs() / scale;
            worst = worst.max(e / LOAD);
            assert!(e <= LOAD, "{what} Q {i}: {} vs {}", q[i], row[6 + i]);
        }
        let n = hexa_face_shape(face, 0.3, -0.2).unwrap();
        for i in 0..4 {
            assert!((n[i] - row[10 + i]).abs() <= EXACT, "{what} N {i}");
        }
        let j = hexa_face_jacobian(&nodes, face, 0.3, -0.2).unwrap();
        assert!(
            (j - row[14]).abs() <= EXACT * row[14],
            "{what} J: {j} vs {}",
            row[14]
        );
        let normal = hexa_face_normal(&nodes, face, 0.3, -0.2).unwrap();
        for (a, e) in [normal.x, normal.y, normal.z].iter().zip(&row[15..18]) {
            assert!((a - e).abs() <= EXACT, "{what} normal: {a} vs {e}");
        }
        let ids = hexa_face_nodes(face).unwrap();
        assert_eq!(
            ids.map(|i| i as f64).as_slice(),
            &row[18..22],
            "{what} nodes"
        );
    }
    println!("field-faces hexahedron: largest load error at {worst:.3} of its tolerance");
}

#[test]
fn hexahedron_volume_source() {
    let element = FieldElement::Hexahedron8(HEX.map(|p| Vec3::new(p[0], p[1], p[2])));
    for row in rows(2.) {
        let q = volume_source(&element, row[2], row[1] as usize).unwrap();
        let scale = row[3..11]
            .iter()
            .fold(f64::MIN_POSITIVE, |a, x| a.max(x.abs()));
        for i in 0..8 {
            assert!(
                (q[i] - row[3 + i]).abs() <= LOAD * scale,
                "order {} Q {i}: {} vs {}",
                row[1],
                q[i],
                row[3 + i]
            );
        }
    }
}

fn reference() -> Vec<Vec3> {
    let mut nodes = Vec::new();
    for i in 0..3 {
        for j in 0..2 {
            for k in 0..2 {
                let (fi, fj, fk) = (i as f64, j as f64, k as f64);
                nodes.push(Vec3::new(
                    0.5 * fi + 0.02 * fj * fk,
                    0.3 * fj + 0.01 * fi * fk,
                    0.25 * fk - 0.015 * fi * fj,
                ));
            }
        }
    }
    nodes.push(Vec3::new(1.25, 0.15, 0.12));
    nodes
}

fn loaded_model() -> ThermalModel {
    let mut m = ThermalModel::new(ThermalMaterial::linear(45., 480., 7800.).unwrap());
    for p in reference() {
        m.add_node(p, 300.).unwrap();
    }
    let id = |i: usize, j: usize, k: usize| 4 * i + 2 * j + k;
    for i in 0..2 {
        m.add_hexahedron([
            id(i, 0, 0),
            id(i + 1, 0, 0),
            id(i + 1, 1, 0),
            id(i, 1, 0),
            id(i, 0, 1),
            id(i + 1, 0, 1),
            id(i + 1, 1, 1),
            id(i, 1, 1),
        ])
        .unwrap();
    }
    let t = m.add_tetrahedron([10, 8, 9, 12]).unwrap();
    m.set_quadrature_order(t, Some(2)).unwrap();
    for n in 0..4 {
        m.set_temperature(n, 320.).unwrap();
        m.set_fixed(n, true).unwrap();
    }
    let face = |element, face, load, order| ElementLoad::Face {
        element,
        face,
        load,
        order,
        compiled_quirks: true,
    };
    m.add_element_load(face(0, 4, HeatLoad::Flux(2000.), 2))
        .unwrap();
    m.add_element_load(face(
        1,
        3,
        HeatLoad::Convection {
            coefficient: 30.,
            fluid: 250.,
        },
        2,
    ))
    .unwrap();
    m.add_element_load(face(
        2,
        3,
        HeatLoad::Radiation {
            emissivity: 0.8,
            environment: 500.,
        },
        3,
    ))
    .unwrap();
    m.add_element_load(face(2, 1, HeatLoad::Flux(-400.), 1))
        .unwrap();
    m.add_element_load(ElementLoad::Volume {
        element: 1,
        source: 5e4,
        order: 2,
        compiled_quirks: true,
    })
    .unwrap();
    m
}

#[test]
fn loaded_model_replay() {
    let rows = rows(3.);
    assert_eq!(rows.len(), 16);
    let mut m = loaded_model();
    let settings = ImplicitSettings {
        max_iterations: 10,
        state_tolerance: 1e-6,
        ..ImplicitSettings::default()
    };
    let largest = |lo: usize, hi: usize, base: f64| {
        rows.iter()
            .flat_map(|r| r[lo..hi].iter().map(move |v| (v - base).abs()))
            .fold(f64::MIN_POSITIVE, f64::max)
    };
    let (st, sdt, sq) = (
        largest(5, 18, 0.),
        largest(5, 18, 300.),
        largest(18, 31, 0.).max(45. * 100.),
    );
    let mut worst = 0f64;
    for row in &rows {
        assert_eq!(row.len(), 31);
        if row[1] > 0. {
            let r = m.step_euler_implicit(20., settings).unwrap();
            assert_eq!(
                r,
                NewtonReport {
                    iterations: row[3] as usize,
                    converged: row[4] == 1.
                }
            );
        }
        assert!((m.time() - row[2]).abs() < 1e-12);
        let q = m.residual().unwrap();
        for i in 0..13 {
            let t = m.temperatures()[i];
            let (e1, e2, e3) = (
                (t - row[5 + i]).abs() / st,
                ((t - 300.) - (row[5 + i] - 300.)).abs() / sdt,
                (q[i] - row[18 + i]).abs() / sq,
            );
            worst = worst.max(e1 / POSITION).max(e2 / STATE).max(e3 / POSITION);
            assert!(
                e1 <= POSITION && e2 <= STATE,
                "step {} T {i}: {t} vs {}",
                row[1],
                row[5 + i]
            );
            assert!(
                e3 <= POSITION,
                "step {} Q {i}: {} vs {}",
                row[1],
                q[i],
                row[18 + i]
            );
        }
    }
    println!("field-faces model: largest error at {worst:.3} of its tolerance");
}

// Rejected loads leave the model unchanged; the documented defaults differ
// from the compiled quirks.
#[test]
fn rejected_loads_and_defaults() {
    let mut m = loaded_model();
    let before = format!("{m:?}");
    let bad = [
        ElementLoad::Face {
            element: 3,
            face: 0,
            load: HeatLoad::Flux(1.),
            order: 1,
            compiled_quirks: false,
        },
        ElementLoad::Face {
            element: 0,
            face: 6,
            load: HeatLoad::Flux(1.),
            order: 1,
            compiled_quirks: false,
        },
        ElementLoad::Face {
            element: 2,
            face: 4,
            load: HeatLoad::Flux(1.),
            order: 1,
            compiled_quirks: false,
        },
        ElementLoad::Face {
            element: 0,
            face: 0,
            load: HeatLoad::Flux(f64::NAN),
            order: 1,
            compiled_quirks: false,
        },
        ElementLoad::Face {
            element: 0,
            face: 0,
            load: HeatLoad::Flux(1.),
            order: 11,
            compiled_quirks: false,
        },
        ElementLoad::Face {
            element: 0,
            face: 0,
            load: HeatLoad::Radiation {
                emissivity: 1.5,
                environment: 300.,
            },
            order: 1,
            compiled_quirks: false,
        },
        ElementLoad::Volume {
            element: 0,
            source: f64::INFINITY,
            order: 1,
            compiled_quirks: false,
        },
        ElementLoad::Volume {
            element: 0,
            source: 1.,
            order: 0,
            compiled_quirks: false,
        },
    ];
    for load in bad {
        assert!(m.add_element_load(load).is_err(), "{load:?}");
    }
    assert_eq!(format!("{m:?}"), before);
    // Radiation from a hotter environment heats the face by the documented
    // law and cools it by the compiled one.
    let nodes = HEX.map(|p| Vec3::new(p[0], p[1], p[2]));
    let hot = HeatLoad::Radiation {
        emissivity: 0.5,
        environment: 900.,
    };
    let documented = hexa_face_load(&nodes, &TEMPS, 1, hot, 2, false).unwrap();
    let compiled = hexa_face_load(&nodes, &TEMPS, 1, hot, 2, true).unwrap();
    assert!(documented.iter().all(|&q| q > 0.) && compiled.iter().all(|&q| q < 0.));
    // A uniform flux over a face totals the flux times the face area.
    let flux = hexa_face_load(&nodes, &[0.; 8], 5, HeatLoad::Flux(10.), 3, false).unwrap();
    let area: f64 = {
        let rule = [
            (-0.774_596_669_241_483_4, 5. / 9.),
            (0., 8. / 9.),
            (0.774_596_669_241_483_4, 5. / 9.),
        ];
        rule.iter()
            .flat_map(|&(u, wu)| {
                rule.iter()
                    .map(move |&(v, wv)| hexa_face_jacobian(&nodes, 5, u, v).unwrap() * wu * wv)
            })
            .sum()
    };
    assert!((flux.iter().sum::<f64>() - 10. * area).abs() < 1e-12);
}

// Face 4 of hexahedron 0 has the fixed nodes 0 and 2 first (face order
// 0, 2, 6, 4): the compiled scatter gives nodes 6 and 4 the heat of nodes
// 0 and 2; by default every node takes its own heat.
#[test]
fn compiled_scatter_shifts_past_fixed_nodes() {
    let flux = |quirks| {
        let mut m = loaded_model();
        let base = m.residual().unwrap();
        m.add_element_load(ElementLoad::Face {
            element: 0,
            face: 4,
            load: HeatLoad::Flux(1000.),
            order: 2,
            compiled_quirks: quirks,
        })
        .unwrap();
        let r = m.residual().unwrap();
        [r[6] - base[6], r[4] - base[4]]
    };
    let nodes: [Vec3; 8] = {
        let x = reference();
        [0, 4, 6, 2, 1, 5, 7, 3].map(|i| x[i])
    };
    let q = hexa_face_load(&nodes, &[0.; 8], 4, HeatLoad::Flux(1000.), 2, false).unwrap();
    // q in face order: nodes 0, 2, 6, 4 of the model.
    let own = flux(false);
    let compiled = flux(true);
    assert!(
        (own[0] - q[2]).abs() < 1e-12 && (own[1] - q[3]).abs() < 1e-12,
        "{own:?} {q:?}"
    );
    assert!(
        (compiled[0] - q[0]).abs() < 1e-12 && (compiled[1] - q[1]).abs() < 1e-12,
        "{compiled:?} {q:?}"
    );
    assert!((q[0] - q[2]).abs() > 1e-3);
}

// Hexahedron 0 has the nodes 0, 4, 6, 2, 1, 5, 7, 3, of which 0 to 3 are
// fixed. ChLoad::LoadIntLoadResidual_F gives the free nodes the first four
// rows of Q; by default every free node takes its own heat. A fixed node
// takes none in both cases.
#[test]
fn volume_source_shifts_past_fixed_nodes() {
    const NODES: [usize; 8] = [0, 4, 6, 2, 1, 5, 7, 3];
    let x = reference();
    let shape = FieldElement::Hexahedron8(NODES.map(|i| x[i]));
    let q = volume_source(&shape, 5e4, 2).unwrap();
    let scale = q.iter().fold(0f64, |a, v| a.max(v.abs()));
    for (compiled_quirks, rows) in [(false, [1, 2, 5, 6]), (true, [0, 1, 2, 3])] {
        let mut m = loaded_model();
        let base = m.residual().unwrap();
        m.add_element_load(ElementLoad::Volume {
            element: 0,
            source: 5e4,
            order: 2,
            compiled_quirks,
        })
        .unwrap();
        let mut expected = [0.; 13];
        for (node, row) in [4, 6, 5, 7].into_iter().zip(rows) {
            expected[node] = q[row];
        }
        for (i, (r, b)) in m.residual().unwrap().iter().zip(&base).enumerate() {
            let error = (r - b - expected[i]).abs();
            assert!(
                error <= POSITION * scale,
                "quirks {compiled_quirks}, node {i}: {error}"
            );
        }
    }
    // The rows differ by much more than the bound, so a shift is visible.
    for (own, shifted) in [(1, 0), (2, 1), (5, 2), (6, 3)] {
        assert!((q[own] - q[shifted]).abs() > 1e-6 * scale, "{q:?}");
    }
}
