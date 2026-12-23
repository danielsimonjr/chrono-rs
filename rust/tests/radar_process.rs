//! Replay of ChFilterRadarProcess::Apply and DBSCAN::Run from
//! rust/tests/radar-process.csv (src/tests/rust/radar-process.sh).
//!
//! Tolerance: four f32 steps relative to the larger of the value and one
//! metre. The C++ works in f32 and the Rust port repeats each f32 operation
//! in the same order. The exception is cosf and sinf: glibc's are not always
//! correctly rounded and the port rounds them from f64, so a coordinate can
//! differ by one f32 step and a sum by the steps of its terms. Indices,
//! counts, cluster numbers and the order of the members must match exactly.
use chrono_rs::{
    math::Vec3,
    radar::{process, Processed, Return, SAMPLE_THRESHOLD},
};

const TABLE: &str = include_str!("radar-process.csv");
const TOLERANCE: f64 = 4. * f32::EPSILON as f64;

fn rows(kind: &str) -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .filter(|l| l.split(',').next() == Some(kind))
        .map(|l| l.split(',').skip(1).map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// The `RadarReturn` of the generator as a Rust return. The C++ bins by
/// `size_t(max(0, objectId))`.
fn radar_return(
    range: f32,
    azimuth: f32,
    elevation: f32,
    v: [f32; 3],
    amplitude: f32,
    id: f32,
) -> Return {
    Return {
        range: range.into(),
        azimuth: azimuth.into(),
        elevation: elevation.into(),
        velocity: Vec3::new(v[0].into(), v[1].into(), v[2].into()),
        rcs: amplitude.into(),
        body: Some(id.max(0.) as usize),
        radial_speed: 0.,
    }
}

/// `Input()` of the generator: exact or correctly rounded float operations.
fn input(scan: i64, i: i64) -> Return {
    let (body, step) = match scan {
        2 => (i % 4, 1f32),
        4 => (if i % 2 == 0 { 1 } else { 3 }, 0.125),
        _ => (0, 0.125),
    };
    let range = 2f32 + (i % 50) as f32 * step + 20f32 * body as f32;
    let azimuth = ((i * 7919) % 601 - 300) as f32 * 0.001f32;
    let elevation = ((i * 104_729) % 201 - 100) as f32 * 0.002f32;
    let v = [
        (i % 13) as f32 * 0.5f32 - 3f32,
        (i % 7) as f32 - 3f32,
        i as f32,
    ];
    let amplitude = if scan == 2 && i % 11 == 0 {
        0.
    } else {
        (1 + i % 5) as f32 * 0.25f32
    };
    let id = if scan == 2 {
        body as f32 - 1f32 + 0.5f32
    } else {
        body as f32
    };
    radar_return(range, azimuth, elevation, v, amplitude, id)
}

fn scan(index: usize) -> Vec<Return> {
    let listed: Vec<_> = rows("3")
        .into_iter()
        .filter(|r| r[0] == index as f64)
        .collect();
    if !listed.is_empty() {
        let f = |r: &[f64], k: usize| r[k] as f32;
        return listed
            .iter()
            .map(|r| {
                radar_return(
                    f(r, 2),
                    f(r, 3),
                    f(r, 4),
                    [f(r, 5), f(r, 6), f(r, 7)],
                    f(r, 8),
                    f(r, 9),
                )
            })
            .collect();
    }
    let count = [0, 0, 600, 10_000, 40_001, 50_000][index];
    (0..count).map(|i| input(index as i64, i)).collect()
}

fn close(a: f64, b: f64, what: &str) -> f64 {
    let error = (a - b).abs() / b.abs().max(1.);
    assert!(error <= TOLERANCE, "{what}: {a} vs {b}");
    error
}

#[test]
fn apply_matches_the_compiled_filter() {
    let (mut checked, mut largest) = (0, 0f64);
    for header in rows("0") {
        let s = header[0] as usize;
        let out = process(&scan(s), 1., 1).unwrap();
        assert_eq!(
            [out.points.len(), out.invalid, out.clusters.len()],
            [header[1] as usize, header[2] as usize, header[3] as usize],
            "scan {s}"
        );
        for r in rows("1").iter().filter(|r| r[0] == s as f64) {
            let p = &out.points[r[1] as usize];
            assert_eq!(p.ray, r[2] as usize, "member order of scan {s}");
            let what = format!("scan {s} slot {}", r[1]);
            for (value, k) in [
                p.position.x,
                p.position.y,
                p.position.z,
                p.velocity.x,
                p.velocity.y,
            ]
            .into_iter()
            .zip(3..)
            {
                largest = largest.max(close(value, r[k], &what));
            }
            assert_eq!(p.cluster as f64, r[8], "{what}");
            checked += 1;
        }
        for r in rows("2").iter().filter(|r| r[0] == s as f64) {
            let c = &out.clusters[r[1] as usize];
            let what = format!("scan {s} cluster {}", r[1]);
            for (k, v) in [c.centroid, c.velocity]
                .iter()
                .flat_map(|v| [v.x, v.y, v.z])
                .enumerate()
            {
                largest = largest.max(close(v, r[2 + k], &what));
            }
            largest = largest.max(close(c.amplitude, r[8], &what));
            // The count is the number of output points of the cluster.
            let members = out
                .points
                .iter()
                .filter(|p| p.cluster == r[1] as usize + 1)
                .count();
            assert_eq!(c.count, members);
            checked += 1;
        }
    }
    println!("{checked} rows, largest relative error {largest:e}");
    assert_eq!(
        checked,
        TABLE
            .lines()
            .filter(|l| l.starts_with("1,") || l.starts_with("2,"))
            .count()
    );
}

#[test]
fn sampling_cuts_only_bins_above_the_threshold() {
    // Scan 3 holds exactly the threshold in one bin; scan 5 one bin above it.
    assert_eq!(scan(3).len(), SAMPLE_THRESHOLD);
    let full = process(&scan(3), 1., 1).unwrap();
    assert_eq!(full.points.len() + full.invalid, SAMPLE_THRESHOLD);
    let sampled = process(&scan(5), 1., 1).unwrap();
    assert_eq!(sampled.points.len() + sampled.invalid, 5000);
}

#[test]
fn neighbor_count_and_radius_change_the_grouping() {
    // Scan 0 at the C++ settings: four clusters, the isolated return is invalid.
    let s0 = scan(0);
    let base = process(&s0, 1., 1).unwrap();
    assert_eq!((base.clusters.len(), base.invalid), (4, 1));
    // Two neighbors: the duplicate 12 m returns and 11 m qualify, 10 m does not.
    let two = process(&s0, 1., 2).unwrap();
    assert_eq!(
        two.points.iter().map(|p| p.ray).collect::<Vec<_>>(),
        [6, 2, 1]
    );
    assert_eq!(two.invalid, 8);
    // A radius below 1 m separates the 10, 11 and 12 m returns.
    let narrow = process(&s0, 0.999, 1).unwrap();
    assert!(narrow.points.iter().all(|p| p.ray != 0 && p.ray != 1));
}

#[test]
fn invalid_input_is_rejected() {
    let s0 = scan(0);
    for (eps, min) in [
        (0., 1),
        (-1., 1),
        (f64::NAN, 1),
        (1e39, 1),
        (1., 0),
        (1., (1 << 21) + 1),
    ] {
        assert!(process(&s0, eps, min).is_none(), "{eps} {min}");
    }
    let mut bad = s0.clone();
    bad[3].range = 1e39;
    assert!(process(&bad, 1., 1).is_none());
    bad = s0.clone();
    bad[2].body = None;
    assert!(process(&bad, 1., 1).is_none());
    bad = s0;
    bad[1].velocity = Vec3::new(f64::INFINITY, 0., 0.);
    assert!(process(&bad, 1., 1).is_none());
    assert_eq!(process(&[], 1., 1).unwrap(), Processed::default());
}

/// The ten points of the DBSCAN cases of the generator.
fn line() -> Vec<[f32; 3]> {
    let mut line: Vec<[f32; 3]> = (0..9)
        .map(|i| [0.5 * (i % 5) as f32, (i / 5) as f32, 0.])
        .collect();
    line.push([0.5, 0., 0.]);
    line
}

#[test]
fn dbscan_matches_the_compiled_run() {
    let members = rows("5");
    for r in rows("4") {
        let points = if r[0] == 4. { Vec::new() } else { line() };
        let clusters = chrono_rs::radar::dbscan(&points, r[1] as f32, r[2] as u32).unwrap();
        assert_eq!(clusters.len(), r[4] as usize, "case {}", r[0]);
        let expected: Vec<_> = members.iter().filter(|m| m[0] == r[0]).collect();
        let flat: Vec<_> = clusters
            .iter()
            .enumerate()
            .flat_map(|(k, c)| {
                c.iter()
                    .enumerate()
                    .map(move |(j, &p)| [k as f64, j as f64, f64::from(p)])
            })
            .collect();
        assert_eq!(flat.len(), expected.len());
        for (actual, e) in flat.iter().zip(&expected) {
            assert_eq!(actual[..], e[1..], "case {}", r[0]);
        }
    }
    assert!(chrono_rs::radar::dbscan(&line(), f32::NAN, 1).is_none());
    assert!(chrono_rs::radar::dbscan(&[[f32::INFINITY, 0., 0.]], 1., 1).is_none());
}
