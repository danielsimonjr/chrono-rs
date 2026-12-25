//! Replay fea-ffrf-component.{json,vtk,csv,txt} (src/tests/rust/fea-ffrf-component.sh): ChFfrfReductionResult::
//! ReadFile, WriteFile, Recover and WriteVTK, ChFfrfBeamRecovery::Recover and ChFfrfRecoveredBeam::Section and
//! SectionRotation (ChFfrfReduction.h) against the compiled C++.
use chrono_rs::{
    ffrf::component::MAX_COMPONENT_BYTES,
    ffrf::reduction::{BeamRecovery, RecoveredBeam, ReductionResult},
    math::{Frame, Quat, Vec3},
};
use std::collections::HashMap;

/// The document is written and read exactly; the recovered values are compared relative to the largest magnitude of
/// their row, 1e-13 (rotations and Rodrigues terms in a different operation order than Eigen's).
const TOLERANCE: f64 = 1e-13;
const FILE: &str = "component.json";

fn fixture(name: &str) -> String {
    std::fs::read_to_string(format!("{}/tests/{name}", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

fn rows() -> HashMap<u32, Vec<f64>> {
    fixture("fea-ffrf-component.csv")
        .lines()
        .map(|line| {
            let mut v = line.split(',');
            let code = v.next().unwrap().parse().unwrap();
            (code, v.map(|x| x.parse().unwrap()).collect())
        })
        .collect()
}

fn texts() -> Vec<(String, String)> {
    fixture("fea-ffrf-component.txt")
        .lines()
        .map(|l| {
            let (a, b) = l.split_once('\t').unwrap();
            (a.to_owned(), b.to_owned())
        })
        .collect()
}

fn text(label: &str) -> String {
    texts().into_iter().find(|(l, _)| l == label).unwrap().1
}

fn compare(label: &str, actual: &[f64], expected: &[f64]) -> f64 {
    assert_eq!(actual.len(), expected.len(), "{label}");
    let scale = expected.iter().fold(1e-300_f64, |m, x| m.max(x.abs()));
    let worst = actual
        .iter()
        .zip(expected)
        .map(|(a, e)| (a - e).abs() / scale)
        .fold(0., f64::max);
    assert!(worst <= TOLERANCE, "{label}: {worst:e}");
    worst
}

fn frame(v: &[f64]) -> Frame {
    Frame::new(
        Vec3::new(v[0], v[1], v[2]),
        Quat::new(v[3], v[4], v[5], v[6]),
    )
}

fn beam_values(b: &RecoveredBeam) -> Vec<f64> {
    let v = |a: Vec3| [a.x, a.y, a.z];
    let q = |r: Quat| [r.w, r.x, r.y, r.z];
    [
        v(b.end_a.force),
        v(b.end_a.torque),
        v(b.end_b.force),
        v(b.end_b.torque),
    ]
    .concat()
    .into_iter()
    .chain(q(b.rotation_a))
    .chain(q(b.rotation_b))
    .collect()
}

/// The variants of the generator: (label, text replaced at its first occurrence, replacement).
pub const VARIANTS: [(&str, &str, &str); 28] = [
    ("not_json", "{", "x{"),
    ("trailing", "\n}\n", "\n} x\n"),
    (
        "format",
        "\"chrono-ffrf-component\"",
        "\"chrono-ffrf-other\"",
    ),
    ("version", "\"version\": 1", "\"version\": 2"),
    (
        "duplicate_key",
        "\"format\": \"chrono-ffrf-component\",",
        "\"format\": \"chrono-ffrf-component\", \"format\": \"x\",",
    ),
    (
        "missing_center",
        "\"reference_center\"",
        "\"reference_centre\"",
    ),
    (
        "center_size",
        "\"reference_center\": [",
        "\"reference_center\": [1.0, ",
    ),
    (
        "offsets_first",
        "\"node_dof_offsets\": [0,",
        "\"node_dof_offsets\": [1,",
    ),
    (
        "offsets_stride",
        "\"node_dof_offsets\": [0, 6, 12,",
        "\"node_dof_offsets\": [0, 6, 10,",
    ),
    ("rotation_unit", "1.0, 0.0, 0.0, 0.0", "1.5, 0.0, 0.0, 0.0"),
    (
        "boundary_repeat",
        "\"boundary_indices\": [0, 1]",
        "\"boundary_indices\": [0, 0]",
    ),
    (
        "count_negative",
        "\"num_requested_modes\": 2",
        "\"num_requested_modes\": -2",
    ),
    (
        "count_float",
        "\"num_dynamic_modes\": 2",
        "\"num_dynamic_modes\": 2.0",
    ),
    ("psi_rows", "\"rows\": 24", "\"rows\": 23"),
    (
        "counts",
        "\"num_gravity_shapes\": 1",
        "\"num_gravity_shapes\": 0",
    ),
    ("too_big", "980.25", "1e999"),
    ("nonnumeric", "980.25", "\"a\""),
    ("beam_node", "\"node_b\": 1", "\"node_b\": 2"),
    ("beam_range", "\"node_b\": 1", "\"node_b\": 6"),
    (
        "section_odd",
        "\"section_shape\": [[",
        "\"section_shape\": [[0.5, ",
    ),
    (
        "section_empty",
        "\"section_shape\": [[",
        "\"section_shape\": [], \"x\": [[",
    ),
    ("no_section", "\"section_shape\"", "\"section_shapes\""),
    ("tet_rotating", "\"nodes\": [2,", "\"nodes\": [0,"),
    (
        "tet_three",
        "\"nodes\": [2, 3, 4, 5]",
        "\"nodes\": [2, 3, 4]",
    ),
    ("tet_range", "\"nodes\": [2,", "\"nodes\": [9,"),
    ("surface_mod3", "\"surface\": [2,", "\"surface\": [5, 2,"),
    ("surface_range", "\"surface\": [2,", "\"surface\": [6,"),
    (
        "beams_object",
        "\"beam_recovery\": [",
        "\"beam_recovery\": {}, \"y\": [",
    ),
];

#[test]
fn reads_and_writes_the_compiled_document_exactly() {
    let json = fixture("fea-ffrf-component.json");
    let result = ReductionResult::read_file(FILE, json.as_bytes()).unwrap();
    assert_eq!(result.write_file().unwrap(), json);
    let beam: &BeamRecovery = &result.beam_recovery[0];
    assert_eq!((beam.element_index, beam.node_a, beam.node_b), (7, 0, 1));
    // The one-point line of the compiled section shape is left out by WriteFile.
    assert_eq!(beam.section_shape.len(), 1);
    assert_eq!(beam.section_shape[0].len(), 5);
    assert_eq!(result.solid_recovery[0].nodes, [2, 3, 4, 5]);
    assert_eq!(result.model.boundary_rotations.len(), 2);
    assert!((beam.reference_rotation.norm() - 1.).abs() < 1e-15);
    assert!(result.m.is_empty() && result.k.is_empty());
    // A written double reads back bit for bit.
    let again = ReductionResult::read_file(FILE, result.write_file().unwrap().as_bytes()).unwrap();
    assert_eq!(again, result);
}

#[test]
fn recovers_as_compiled() {
    let rows = rows();
    let result =
        ReductionResult::read_file(FILE, fixture("fea-ffrf-component.json").as_bytes()).unwrap();
    let f = frame(&rows[&1]);
    let q = &rows[&0];
    let state = result.recover(&f, q).unwrap();
    let nodes: Vec<f64> = state
        .nodes
        .iter()
        .flat_map(|n| {
            [
                n.position.x,
                n.position.y,
                n.position.z,
                n.rotation.w,
                n.rotation.x,
                n.rotation.y,
                n.rotation.z,
            ]
        })
        .collect();
    let mut worst = compare("nodes", &nodes, &rows[&2]);
    worst = worst.max(compare("beam", &beam_values(&state.beams[0]), &rows[&3]));
    let mut sections = Vec::new();
    for eta in [-1.0, -0.35, 0.0, 0.6, 1.0] {
        let w = state.beams[0].section(eta).unwrap();
        let r = state.beams[0].section_rotation(eta).unwrap();
        sections.extend([
            eta, w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z, r.w, r.x,
            r.y, r.z,
        ]);
    }
    worst = worst.max(compare("sections", &sections, &rows[&4]));
    worst = worst.max(compare("solid", &state.solids[0], &rows[&5]));
    let u: &[f64; 12] = rows[&6][..12].try_into().unwrap();
    let alone = result.beam_recovery[0].recover(&f, u).unwrap();
    worst = worst.max(compare(
        "beam recovery",
        &beam_values(&alone),
        &rows[&6][12..],
    ));
    // WriteVTK: the same text, numbers within the tolerance of their line.
    let vtk = result.write_vtk(&f, q).unwrap();
    let expected = fixture("fea-ffrf-component.vtk");
    assert_eq!(vtk.lines().count(), expected.lines().count());
    for (a, e) in vtk.lines().zip(expected.lines()) {
        let (ta, te): (Vec<_>, Vec<_>) = (a.split(' ').collect(), e.split(' ').collect());
        match te
            .iter()
            .map(|x| x.parse::<f64>())
            .collect::<Result<Vec<_>, _>>()
        {
            Ok(numbers) if numbers.len() == ta.len() => {
                let actual: Vec<f64> = ta.iter().map(|x| x.parse().unwrap()).collect();
                worst = worst.max(compare(e, &actual, &numbers));
            }
            _ => assert_eq!(a, e),
        }
    }
    println!("fea_ffrf_component: largest relative error {worst:e}");
}

#[test]
fn refuses_as_compiled() {
    let rows = rows();
    let json = fixture("fea-ffrf-component.json");
    let result = ReductionResult::read_file(FILE, json.as_bytes()).unwrap();
    let f = frame(&rows[&1]);
    let q = &rows[&0];
    let message = |r: Result<(), chrono_rs::ffrf::reduction::ReductionError>| {
        r.map_or_else(|e| e.0, |()| "ok".to_owned())
    };
    assert_eq!(
        message(result.recover(&f, &q[..14]).map(drop)),
        text("recover_incomplete")
    );
    let mut u: [f64; 12] = rows[&6][..12].try_into().unwrap();
    u[9..12].copy_from_slice(&[2., -2., 1.5]);
    assert_eq!(
        message(result.beam_recovery[0].recover(&f, &u).map(drop)),
        text("chart_cut")
    );
    let state = result.recover(&f, q).unwrap();
    assert_eq!(
        message(state.beams[0].section(1.5).map(drop)),
        text("section_above")
    );
    assert_eq!(
        message(state.beams[0].section_rotation(-1.0000001).map(drop)),
        text("section_below")
    );
    let mut bad = result.clone();
    bad.model.kbar[0] = f64::NAN;
    assert_eq!(message(bad.write_file().map(drop)), text("write_nonfinite"));
    for (label, find, replace) in VARIANTS {
        let variant = json.replacen(find, replace, 1);
        assert_ne!(variant, json, "{label}");
        let outcome = message(ReductionResult::read_file(FILE, variant.as_bytes()).map(drop));
        assert_eq!(outcome, text(label), "{label}");
    }
    assert_eq!(texts().len(), 5 + VARIANTS.len());
    // Without the surface entry the surface is that of the tetrahedra.
    let without = json.replacen("\n    \"surface\": [2, 3, 4, 2, 4, 5],", "", 1);
    let surface: Vec<f64> = ReductionResult::read_file(FILE, without.as_bytes())
        .unwrap()
        .surface
        .iter()
        .flatten()
        .map(|&i| f64::from(i))
        .collect();
    assert_eq!(surface, rows[&7]);
    // The size limit of this port: the document padded with spaces to the limit reads, one byte more is refused.
    let mut padded = json.clone().into_bytes();
    padded.resize(MAX_COMPONENT_BYTES, b' ');
    assert_eq!(ReductionResult::read_file(FILE, &padded).unwrap(), result);
    padded.push(b' ');
    assert_eq!(
        ReductionResult::read_file(FILE, &padded).unwrap_err().0,
        format!("FFRF component file {FILE} has {} bytes, above the limit {MAX_COMPONENT_BYTES} of this port", MAX_COMPONENT_BYTES + 1)
    );
}
