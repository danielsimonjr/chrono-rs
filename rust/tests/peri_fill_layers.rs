//! Replay of src/tests/rust/peri-fill-layers.sh: the layered
//! ChPeridynamics::FillBox with three layers, as compiled and as documented.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    peridynamics::{Error, Fill},
};

fn fill() -> Fill {
    Fill {
        spacing: 0.5,
        frame: Frame::new(
            Vec3::new(2., -3., 1.),
            Quat::from_axis_angle(Vec3::new(1., 2., 2.) * (1. / 3.), 0.7),
        ),
        horizon_factor: 2.5,
        collision_factor: 0.375,
    }
}

const LENGTHS: Vec3 = Vec3::new(3., 1., 0.5);
const LAYERS: [f64; 3] = [1., 0.75, 1.];

#[test]
fn layers_replay_the_compiled_fill_box() {
    // One rotation and translation of magnitude 4 m; volumes are quotients.
    const POSITION: f64 = 1e-13;
    const RELATIVE: f64 = 1e-14;
    let rows: Vec<Vec<f64>> = include_str!("peri-fill-layers.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 24);
    let full = 3. * 1. * 0.5 / 12.;
    for case in 0..2 {
        let randomness = if case == 0 { 0. } else { 0.35 };
        let layered = fill()
            .layered_box(LENGTHS, randomness, 11, &LAYERS, true)
            .unwrap();
        let expected: Vec<_> = rows.iter().filter(|r| r[0] == case as f64).collect();
        assert_eq!(layered.cloud.nodes.len(), expected.len());
        for ((node, layers), r) in layered
            .cloud
            .nodes
            .iter()
            .zip(&layered.layers)
            .zip(expected)
        {
            assert!(
                (node.position - Vec3::new(r[2], r[3], r[4])).norm() < POSITION,
                "{r:?}"
            );
            // The C++ keeps the full mass on a shared node.
            assert!((800. * full - r[5]).abs() <= RELATIVE * r[5]);
            assert!((node.volume - r[6]).abs() <= RELATIVE * r[6], "{r:?}");
            assert_eq!(node.boundary, r[8] != 0.);
            let mut member = [0.; 3];
            member[layers.0] = 1.;
            if let Some(next) = layers.1 {
                member[next] = 1.;
            }
            assert_eq!(member[..], r[9..12], "{r:?}");
        }
    }
}

#[test]
fn documented_layers_end_at_the_summed_thicknesses() {
    let layered = fill().layered_box(LENGTHS, 0., 0, &LAYERS, false).unwrap();
    // Cells of 0.5 m along x; layer ends at 1, 1.75 and 2.75 m. Only the
    // cell [1.5, 2) crosses an end; the last cell crosses the end of the
    // last layer, which has no next layer.
    let per_x: Vec<_> = layered.layers.chunks(2).map(|c| c[0]).collect();
    assert_eq!(
        per_x,
        [
            (0, None),
            (0, None),
            (1, None),
            (1, Some(2)),
            (2, None),
            (2, None)
        ]
    );
    let full = 3. * 0.5 / 12.;
    for (node, layers) in layered.cloud.nodes.iter().zip(&layered.layers) {
        let v = if layers.1.is_some() { 0.5 * full } else { full };
        assert!((node.volume - v).abs() < 1e-15);
    }
    // Past every layer end a node belongs to the last layer.
    let short = fill()
        .layered_box(LENGTHS, 0., 0, &[0.5, 0.5], false)
        .unwrap();
    assert_eq!(short.layers[2 * 5], (1, None));
    // As compiled (layer ends 1, 1.75, 1.75 m) the cells past every end
    // keep the first layer of the previous cell, and a cell that touches an
    // end is shared.
    let compiled = fill().layered_box(LENGTHS, 0., 0, &LAYERS, true).unwrap();
    assert_eq!(compiled.layers[2], (0, Some(1)));
    assert_eq!(compiled.layers[2 * 5], (1, None));
}

#[test]
fn layer_input_is_validated() {
    let f = fill();
    for layers in [
        &[][..],
        &[0.][..],
        &[1., f64::NAN][..],
        &[-1.][..],
        &[1.; 65][..],
    ] {
        assert_eq!(
            f.layered_box(LENGTHS, 0., 0, layers, false).err(),
            Some(Error::InvalidInput)
        );
    }
    // A last-layer cell that reaches the end reads past the C++ layer list.
    assert_eq!(
        f.layered_box(LENGTHS, 0., 0, &[3.], true).err(),
        Some(Error::InvalidInput)
    );
    assert!(f.layered_box(LENGTHS, 0., 0, &[3.], false).is_ok());
}

/// 3 * 0.1 is above 0.3 in f64 and 0.1 + 0.7 is below 0.8: cells that only
/// touch the end of a layer stay whole.
#[test]
fn rounded_layer_ends_share_no_cell() {
    let cells = |thicknesses: &[f64]| -> Vec<(usize, Option<usize>)> {
        let lengths = Vec3::new(1.05, 0.1, 0.1);
        let cloud = Fill::new(0.1)
            .layered_box(lengths, 0., 0, thicknesses, false)
            .unwrap();
        let volume = lengths.x * lengths.y * lengths.z / 10.;
        for (node, (_, shared)) in cloud.cloud.nodes.iter().zip(&cloud.layers) {
            let expected = if shared.is_some() {
                volume / 2.
            } else {
                volume
            };
            assert_eq!(node.volume, expected);
        }
        cloud.layers
    };
    for ends in [
        vec![3, 6, 10],
        vec![6, 7, 8, 10],
        vec![1, 8, 10],
        (1..=10).collect(),
    ] {
        let mut start = 0;
        let mut thicknesses = Vec::new();
        let mut expected = Vec::new();
        for (layer, &end) in ends.iter().enumerate() {
            thicknesses.push((end - start) as f64 / 10.);
            expected.extend(vec![(layer, None); end - start]);
            start = end;
        }
        assert_eq!(cells(&thicknesses), expected, "{thicknesses:?}");
    }
    // A real overlap, however small against the cell, is still shared.
    assert_eq!(cells(&[0.3 - 1e-6, 0.8])[2], (0, Some(1)));
    assert_eq!(cells(&[0.3 + 1e-6, 0.8])[3], (0, Some(1)));
}
