// Run beside cache.csv from mesh-cache.sh, or pass the CSV path.
// The cache evolves entirely from input operations. Expected slots are read
// only for comparison, including the distance stored after each refresh.
use chrono_rs::{
    geometry::{CachedContact, ContactManifold, ManifoldPoint},
    math::{Frame, Quat, Vec3},
};

fn xyz(row: &[f64], i: usize) -> Vec3 {
    Vec3::new(row[i], row[i + 1], row[i + 2])
}

fn pose(row: &[f64], i: usize) -> Frame {
    Frame {
        position: xyz(row, i),
        rotation: Quat::new(row[i + 3], row[i + 4], row[i + 5], row[i + 6]),
    }
}

fn point(row: &[f64]) -> CachedContact {
    CachedContact {
        point: ManifoldPoint {
            local_a: xyz(row, 0),
            local_b: xyz(row, 3),
            normal_on_b: xyz(row, 6),
        },
        distance: row[9],
    }
}

fn main() {
    let path = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "cache.csv".into());
    let input = std::fs::read_to_string(path).unwrap();
    let mut cache = ContactManifold::default();
    let mut operations = [0usize; 3];
    let mut sizes = [0usize; 5];
    let mut case = None;
    let mut frame = 0;
    for line in input.lines().skip(1) {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert!(row.len() >= 29 && row.iter().all(|v| v.is_finite()));
        let op = row[2] as usize;
        let count = row[28] as usize;
        assert!(op < 3 && row[2] == op as f64);
        assert!(count <= 4 && row[28] == count as f64);
        assert_eq!(row.len(), 29 + 10 * count);
        if op == 0 {
            cache = ContactManifold::default();
            case = Some(row[0]);
            frame = 0;
        }
        assert_eq!(case, Some(row[0]));
        assert_eq!(row[1], frame as f64);
        let label = format!("case {} frame {frame}", row[0]);
        if op != 0 {
            let candidate = (op == 1).then(|| point(&row[18..28]));
            cache
                .update(pose(&row, 4), pose(&row, 11), candidate, row[3])
                .unwrap_or_else(|| panic!("{label}: update rejected"));
        }
        // Slot order matters for subsequent replacement and removal.
        assert_eq!(cache.points().len(), count, "{label}");
        for (slot, expected) in row[29..].chunks_exact(10).enumerate() {
            let actual = &cache.points()[slot];
            let expected = point(expected);
            assert_eq!(actual.point, expected.point, "{label} slot {slot}");
            assert_eq!(actual.distance, expected.distance, "{label} slot {slot}");
        }
        operations[op] += 1;
        sizes[count] += 1;
        frame += 1;
    }
    println!("Operations [reset, insert and refresh, refresh only] {operations:?}");
    println!("Frames by cache size 0..4 {sizes:?}");
    assert_eq!(operations, [10, 506, 58]);
    assert!(sizes.iter().all(|&n| n > 0));
}
