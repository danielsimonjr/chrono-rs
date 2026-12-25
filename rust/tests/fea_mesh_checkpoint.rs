//! The internal state of ChMesh: ChMesh::SaveInternalState and LoadInternalState on the mixed mesh of
//! src/tests/rust/fea-mixed-step.sh (option --checkpoint), against the compiled library.
//! Tolerance, declared before the comparison: 1e-9 relative to the largest value of the record.
use chrono_rs::ancf_core::{Element as _, Error};
use chrono_rs::chrono_io::checkpoint_block::{
    CheckpointEntry, CheckpointError, CheckpointReader, CheckpointWriter,
};
use chrono_rs::fea::step::Mesh;
use chrono_rs::hexa_ancf_3813::{Hexa3813, Law, Material};

#[path = "common/csv.rs"]
mod csv;
#[path = "common/fea_mixed.rs"]
mod fea_mixed;

const TOLERANCE: f64 = 1e-9;
const DT: f64 = 1e-3;
/// The five enhanced strain parameters of the shell in the block of the port.
const STRAIN: std::ops::Range<usize> = 60..65;

/// The mesh with a fixed node without mass in the place of the body.
fn mesh() -> Mesh {
    fea_mixed::elements(&csv::rows(include_str!("fea-mixed-step.csv")), true, false)
}

fn saved(mesh: &Mesh) -> Vec<f64> {
    let mut writer = CheckpointWriter::default();
    mesh.save_internal_state(&mut writer).unwrap();
    let number = |e: &CheckpointEntry| match e {
        CheckpointEntry::Number(v) => *v,
        CheckpointEntry::Bytes(_) => panic!("bytes in the block of a mesh"),
    };
    writer.entries().iter().map(number).collect()
}

fn load(mesh: &mut Mesh, values: &[f64]) -> Result<(), CheckpointError> {
    let entries = values.iter().map(|&v| CheckpointEntry::Number(v)).collect();
    mesh.load_internal_state(&mut CheckpointReader::new(entries))
}

/// The block of the port from one of Chrono: the node 0 of the port, the fixed body that ChMesh does not hold, counts as a node
/// and as a fixed one, has the first block (index, length, eight rates) and shifts the indices of the others.
fn with_body(chrono: &[f64]) -> Vec<f64> {
    let mut block = chrono.to_vec();
    block[0] += 1.;
    block[2] += 1.;
    block[3] += 1.;
    let mut at = 4;
    for _ in 0..chrono[3] as usize {
        block[at] += 1.;
        at += 2 + block[at + 1] as usize;
    }
    block.splice(4..4, saved(&mesh())[4..14].iter().copied());
    block
}

fn records() -> Vec<Vec<f64>> {
    csv::rows(include_str!("fea-mixed-checkpoint.csv"))
}

fn record(rows: &[Vec<f64>], id: f64) -> &[f64] {
    &rows.iter().find(|r| r[0] == id).unwrap()[1..]
}

fn error(got: &[f64], expected: &[f64]) -> f64 {
    assert_eq!(got.len(), expected.len());
    let scale = expected.iter().fold(0f64, |m, x| m.max(x.abs()));
    let differences = got.iter().zip(expected).map(|(g, e)| (g - e).abs());
    differences.fold(0., f64::max) / scale
}

fn advance(mesh: &mut Mesh) -> Vec<f64> {
    mesh.step_chrono_implicit(DT).unwrap();
    let (mut x, v) = mesh.state();
    x.extend(v);
    x
}

/// The state of Chrono after step 10 in a mesh that has made no step.
fn restarted(rows: &[Vec<f64>]) -> Mesh {
    let mut mesh = mesh();
    mesh.set_state(record(rows, 30.), record(rows, 31.))
        .unwrap();
    mesh.set_accelerations(record(rows, 32.)).unwrap();
    load(&mut mesh, &with_body(record(rows, 33.))).unwrap();
    mesh
}

#[test]
fn blocks_and_restarts_match_chrono() {
    let rows = records();
    let (mut samples, mut largest) = (0, 0f64);
    let mut check = |what: &str, got: &[f64], expected: &[f64]| {
        let error = error(got, expected);
        println!("{what}: {} values, error {error:e}", got.len());
        assert!(error <= TOLERANCE, "{what}: {error:e}");
        largest = largest.max(error);
        samples += got.len();
    };
    let mut mesh = mesh();
    assert_eq!(f64::from(mesh.supports_checkpoint()), record(&rows, 35.)[0]);
    check("new mesh", &saved(&mesh), &with_body(record(&rows, 34.)));
    for _ in 0..10 {
        advance(&mut mesh);
    }
    let (x, v) = mesh.state();
    check("x", &x, record(&rows, 30.));
    check("v", &v, record(&rows, 31.));
    check("a", &mesh.accelerations(), record(&rows, 32.));
    check("block", &saved(&mesh), &with_body(record(&rows, 33.)));
    // The rates of the rotations and the enhanced strain of the shell, far below the Jacobian behind them.
    for (what, part) in [("rates", 14..54), ("enhanced strain", STRAIN)] {
        let expected = with_body(record(&rows, 33.));
        check(what, &saved(&mesh)[part.clone()], &expected[part]);
    }
    let mut second = restarted(&rows);
    check(
        "loaded block",
        &saved(&second),
        &with_body(record(&rows, 33.)),
    );
    for k in 1..=10 {
        let step = f64::from(k);
        check("same mesh", &advance(&mut mesh), record(&rows, 40. + step));
        check("restart", &advance(&mut second), record(&rows, 60. + step));
    }
    // Measured: 6.9e-10, of the enhanced strain.
    println!("{samples} samples, largest relative error {largest:e}");
}

/// A saved mesh continues in a new one with the same bits, but for the rounding of the rates of the rotation.
#[test]
fn a_restart_continues_the_mesh() {
    let mut first = mesh();
    for _ in 0..5 {
        advance(&mut first);
    }
    let mut second = mesh();
    let (x, v) = first.state();
    second.set_state(&x, &v).unwrap();
    second.set_accelerations(&first.accelerations()).unwrap();
    load(&mut second, &saved(&first)).unwrap();
    for _ in 0..5 {
        let expected = advance(&mut first);
        let error = error(&advance(&mut second), &expected);
        assert!(error < 1e-13, "{error:e}");
    }
}

#[test]
fn refused_blocks_leave_the_mesh_unchanged() {
    let rows = records();
    let mut mesh = restarted(&rows);
    let state = (mesh.state(), mesh.accelerations(), saved(&mesh));
    let mut other = state.2.clone();
    // The rate of the rotation of the last node, then the enhanced strain of the shell.
    let (rate, shell) = (4 + 4 * 10 + 2, 4 + 5 * 10 + 1);
    assert_eq!((other[rate - 1], other[shell]), (8., 1.));
    other[rate + 1] += 0.5;
    let block = |at: usize, value: f64| {
        let mut block = other.clone();
        block[at] = value;
        block
    };
    let mut refused = vec![
        block(0, 20.),
        block(1, 3.),
        block(2, 7.),
        block(3, 6.),
        block(rate - 2, 21.),
        block(rate - 1, 7.),
        block(rate + 1, f64::NAN),
        block(shell, 4.),
        // The layers of the shell, the sizes of its matrices and a parameter.
        block(shell + 2, 2.),
        block(shell + 3, 4.),
        block(shell + 11, 4.),
        block(shell + 5, f64::INFINITY),
        other[..other.len() - 1].to_vec(),
        vec![],
    ];
    refused.push([&other[..], &[0.]].concat());
    // Every other element has no block: the same values for the tetrahedron.
    refused.push(block(shell, 0.));
    for (i, values) in refused.iter().enumerate() {
        assert!(load(&mut mesh, values).is_err(), "block {i}");
        let now = (mesh.state(), mesh.accelerations(), saved(&mesh));
        assert_eq!(now, state, "block {i}");
    }
    load(&mut mesh, &other).unwrap();
    assert_ne!(mesh.state(), state.0);
    // The Jacobian of the enhanced strain is symmetric in every compiled block. Different values show that a loaded block
    // is saved in the same order.
    let first = shell + 12;
    assert_eq!(other[first - 2..first], [5., 5.]);
    for (i, value) in other[first..first + 25].iter_mut().enumerate() {
        *value = 1. + i as f64;
    }
    load(&mut mesh, &other).unwrap();
    assert_eq!(saved(&mesh)[first..first + 25], other[first..first + 25]);
    let entries = vec![CheckpointEntry::Bytes(vec![1])];
    let mut reader = CheckpointReader::new(entries);
    assert!(mesh.load_internal_state(&mut reader).is_err());
    assert_eq!(reader.position(), 0);
}

/// A block that fails after the first shell gives that shell its earlier values back.
#[test]
fn a_refused_block_restores_the_elements_before_it() {
    let mut mesh = restarted(&records());
    let before = saved(&mesh);
    let mut values = before.clone();
    // The first enhanced strain of the shell, then a number after the last block.
    values[STRAIN.start] += 1.;
    values.push(0.);
    assert!(load(&mut mesh, &values).is_err());
    assert_eq!(saved(&mesh), before);
    values.pop();
    load(&mut mesh, &values).unwrap();
    assert_ne!(saved(&mesh), before);
}

/// The bricks: the nine enhanced parameters of ChElementHexaANCF_3813, and the plastic state of ChElementHexaANCF_3813_9.
#[test]
fn bricks_keep_their_blocks() {
    let block: Vec<f64> = [9., 1.].into_iter().chain((1..10).map(f64::from)).collect();
    let lengths = [0.4, 0.2, 0.1];
    let corners: Vec<f64> = [[0, 0], [1, 0], [1, 1], [0, 1]]
        .into_iter()
        .cycle()
        .take(8)
        .enumerate()
        .flat_map(|(i, [x, y])| {
            [
                0.4 * f64::from(x),
                0.2 * f64::from(y),
                0.1 * f64::from(i > 3),
            ]
        })
        .collect();
    let material = Material::new(1e6, 0.3, 1000.).unwrap();
    let mut brick = Hexa3813::new(&corners, lengths, &material, Law::LinearElastic).unwrap();
    brick.load_internal_state(&block).unwrap();
    assert_eq!(brick.eas_parameters()[8], 9.);
    assert_eq!(brick.internal_state(), block);
    let mut other = block.clone();
    other[4] = f64::NAN;
    for bad in [&other[..], &block[..10], &block[1..], &[]] {
        assert_eq!(brick.load_internal_state(bad), Err(Error::InvalidInput));
        assert_eq!(brick.internal_state(), block);
    }
}
