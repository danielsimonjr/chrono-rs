//! The counts of ChShaft against the compiled class (src/tests/rust/shaft-coordinates.sh). Integers: exact.
use chrono_rs::shaft::Shaft;

#[test]
fn counts_match_the_compiled_shaft() {
    let row: Vec<usize> = include_str!("shaft-coordinates.csv")
        .trim()
        .split(',')
        .map(|v| v.parse().unwrap())
        .collect();
    let counts = [
        Shaft::COORDINATES, // GetNumCoordsPosLevel
        Shaft::COORDINATES, // GetLoadableNumCoordsPosLevel
        Shaft::COORDINATES, // GetLoadableNumCoordsVelLevel
        Shaft::COORDINATES, // GetNumFieldCoords
        Shaft::SUB_BLOCKS,
        Shaft::sub_block_size(0),
        Shaft::sub_block_size(3),
    ];
    assert_eq!(counts[..], row[..]);
}
