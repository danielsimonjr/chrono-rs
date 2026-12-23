//! Replay of ChFilterRadarProcess::Apply and DBSCAN::Run from
//! rust/tests/radar-process.csv (src/tests/rust/radar-process.sh).
//!
//! Tolerance, counted in f32 steps (units in the last place of f32): the C++
//! works in f32 and the Rust port repeats each f32 operation in the same
//! order. The exception is cosf and sinf: glibc's are not always correctly
//! rounded and the port rounds them from f64. A coordinate is a product of
//! two of them, so it can differ by [POINT_STEPS] steps (the largest
//! measured is 2). A centroid sums such coordinates; where the terms cancel,
//! its own steps say nothing, so its difference is bounded by [MEAN_STEPS]
//! steps of the mean absolute member coordinate, the bound of a mean of
//! terms within [POINT_STEPS] (the largest measured is 1 step of the mean;
//! 26 steps of the centroid itself). Velocities and amplitudes
//! are copies, and their sums run in the same order: they match exactly.
//! Indices, counts, cluster numbers and the order of the members must match
//! exactly.
use chrono_rs::{
    math::Vec3,
    noise::Minstd0,
    radar::{process_with, Processed, Return, SAMPLE_THRESHOLD},
};

/// ChFilterRadarProcess as compiled, with the range test of Kdtree.cpp:156.
fn process(returns: &[Return], epsilon: f64, min_neighbors: usize) -> Option<Processed> {
    process_with(returns, epsilon, min_neighbors, true)
}

const TABLE: &str = include_str!("radar-process.csv");
const POINT_STEPS: u64 = 2;
const MEAN_STEPS: f64 = 2.;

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

/// Key of an f32 on a line where neighbouring values differ by one; +0 and
/// -0 share a key.
fn key(v: f64, what: &str) -> i64 {
    let x = v as f32;
    assert_eq!(f64::from(x), v, "{what}: {v} is not an f32 value");
    let bits = i64::from(x.to_bits() as i32);
    if bits < 0 {
        i64::from(i32::MIN) - bits
    } else {
        bits
    }
}

/// The distance between two f32 values in f32 steps, at most `limit`.
fn steps(a: f64, b: f64, limit: u64, what: &str) -> u64 {
    let steps = key(a, what).abs_diff(key(b, what));
    assert!(steps <= limit, "{what}: {a} vs {b}, {steps} f32 steps");
    steps
}

/// The difference of two sums in f32 steps of `scale`, at most [MEAN_STEPS].
fn scaled(a: f64, b: f64, scale: f64, what: &str) -> f64 {
    let step = f64::from(f32::EPSILON) * f64::from((scale as f32).max(f32::MIN_POSITIVE));
    let step = 2f64.powi(step.log2().floor() as i32);
    let error = (a - b).abs() / step;
    assert!(
        error <= MEAN_STEPS,
        "{what}: {a} vs {b}, {error} steps of {scale}"
    );
    error
}

#[test]
fn apply_matches_the_compiled_filter() {
    let (mut checked, mut largest, mut largest_mean) = (0, 0u64, 0f64);
    let slots = rows("1");
    for header in rows("0") {
        let s = header[0] as usize;
        let out = process(&scan(s), 1., 1).unwrap();
        assert_eq!(
            [out.points.len(), out.invalid, out.clusters.len()],
            [header[1] as usize, header[2] as usize, header[3] as usize],
            "scan {s}"
        );
        for r in slots.iter().filter(|r| r[0] == s as f64) {
            let p = &out.points[r[1] as usize];
            assert_eq!(p.ray, r[2] as usize, "member order of scan {s}");
            let what = format!("scan {s} slot {}", r[1]);
            for (k, value) in [p.position.x, p.position.y, p.position.z]
                .into_iter()
                .enumerate()
            {
                largest = largest.max(steps(value, r[3 + k], POINT_STEPS, &what));
            }
            steps(p.velocity.x, r[6], 0, &what);
            steps(p.velocity.y, r[7], 0, &what);
            steps(p.amplitude, r[9], 0, &what);
            assert_eq!(p.cluster as f64, r[8], "{what}");
            checked += 1;
        }
        for r in rows("2").iter().filter(|r| r[0] == s as f64) {
            let c = &out.clusters[r[1] as usize];
            let what = format!("scan {s} cluster {}", r[1]);
            // The mean absolute coordinate of the C++ members of the cluster.
            let members: Vec<_> = slots
                .iter()
                .filter(|m| m[0] == s as f64 && m[8] == r[1] + 1.)
                .collect();
            for (k, v) in [c.centroid.x, c.centroid.y, c.centroid.z]
                .into_iter()
                .enumerate()
            {
                let scale =
                    members.iter().map(|m| m[3 + k].abs()).sum::<f64>() / members.len() as f64;
                largest_mean = largest_mean.max(scaled(v, r[2 + k], scale, &what));
            }
            for (k, v) in [c.velocity.x, c.velocity.y, c.velocity.z, c.amplitude]
                .into_iter()
                .enumerate()
            {
                steps(v, r[5 + k], 0, &what);
            }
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
    println!("{checked} rows, largest error {largest} f32 steps, {largest_mean} steps of the mean");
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
fn a_wall_over_many_bodies_passes_the_visit_limit_and_still_clusters() {
    // A wall 10 m ahead in a 512 by 256 scan, row by row, over 16 bodies of
    // 8192 returns, so that no bin is sampled. The tree of the C++ degenerates
    // in scan order.
    let (w, h) = (512, 256);
    let wall: Vec<Return> = (0..w * h)
        .map(|i| {
            let azimuth = -0.6 + 1.2 * (i % w) as f64 / (w - 1) as f64;
            let elevation = -0.15 + 0.3 * (i / w) as f64 / (h - 1) as f64;
            Return {
                range: 10. / (azimuth.cos() * elevation.cos()),
                azimuth,
                elevation,
                velocity: Vec3::ZERO,
                rcs: 1.,
                body: Some(i * 16 / (w * h)),
                radial_speed: 0.,
            }
        })
        .collect();
    let out = process(&wall, 1., 1).unwrap();
    assert_eq!((out.points.len(), out.invalid), (w * h, 0));
    assert_eq!(out.clusters.len(), 1);
    // Past the limit the members are in input order.
    assert!(out.points.windows(2).all(|p| p[0].ray < p[1].ray));
    assert!((out.clusters[0].centroid.x - 10.).abs() < 1e-3);
}

#[test]
fn shuffle_matches_the_compiled_libstdcxx() {
    // std::shuffle of 0..length with a fresh std::default_random_engine, on
    // both paths of libstdc++ (46340 and 46341 items are the two sides).
    let mut lengths = Vec::new();
    for line in TABLE.lines().filter(|l| l.starts_with("6,")) {
        let v: Vec<u64> = line
            .split(',')
            .skip(1)
            .map(|x| x.parse().unwrap())
            .collect();
        let n = v[0] as usize;
        let mut items: Vec<u32> = (0..n as u32).collect();
        Minstd0::new(1).shuffle(&mut items).unwrap();
        let checksum = items
            .iter()
            .zip(1u32..)
            .fold(0u32, |sum, (&x, k)| sum.wrapping_add(k.wrapping_mul(x)));
        assert_eq!(u64::from(checksum), v[1], "length {n}");
        let first: Vec<u64> = items.iter().take(8).map(|&x| u64::from(x)).collect();
        assert_eq!(first, v[2..], "length {n}");
        lengths.push(n);
    }
    assert!(lengths.contains(&46_340) && lengths.contains(&46_341) && lengths.contains(&2));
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

/// The points of DBSCAN case `c` of the generator.
fn case_points(c: f64) -> Vec<[f32; 3]> {
    match c as u32 {
        4 => Vec::new(),
        7 => vec![[0., 5., 5.], [0., 0., 0.], [-1., 0., 0.]],
        _ => line(),
    }
}

#[test]
fn dbscan_matches_the_compiled_run() {
    let members = rows("5");
    let cases = rows("4");
    assert_eq!(cases.len(), 8);
    for r in cases {
        let points = case_points(r[0]);
        let clusters =
            chrono_rs::radar::dbscan_with(&points, r[1] as f32, r[2] as u32, true).unwrap();
        // The inclusive default differs in cases 0, 1 and 7, where a point
        // lies at exactly epsilon behind a splitting plane: point 8 of the
        // second line in cases 0 and 1, point 1 seen from point 2 in case 7.
        let inclusive = chrono_rs::radar::dbscan(&points, r[1] as f32, r[2] as u32).unwrap();
        let expected: Vec<Vec<u32>> = match r[0] as u32 {
            0 => vec![vec![0, 9, 1, 2, 3, 4], vec![5, 6, 7, 8]],
            1 => vec![vec![0, 9, 1, 2, 3], vec![6, 7]],
            7 => vec![vec![1, 2]],
            _ => clusters.clone(),
        };
        assert_eq!(inclusive, expected, "case {}", r[0]);
        if [0., 1., 7.].contains(&r[0]) {
            assert_ne!(inclusive, clusters, "case {}", r[0]);
        }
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
#[test]
fn the_inclusive_range_differs_from_the_compiled_filter_only_at_a_plane() {
    // Scan 6: return 2 lies at exactly 1 m in front of the plane x = X that
    // return 0 sets in the tree and return 1 lies on it. The compiled filter
    // keeps returns 1 only; the inclusive default keeps returns 1 and 2.
    let compiled = process(&scan(6), 1., 1).unwrap();
    assert_eq!(
        (
            compiled.points.len(),
            compiled.invalid,
            compiled.clusters.len()
        ),
        (1, 2, 1)
    );
    let inclusive = chrono_rs::radar::process(&scan(6), 1., 1).unwrap();
    assert_eq!(
        (
            inclusive.points.len(),
            inclusive.invalid,
            inclusive.clusters.len()
        ),
        (2, 1, 1)
    );
    assert_eq!(
        inclusive.points.iter().map(|p| p.ray).collect::<Vec<_>>(),
        [1, 2]
    );
    assert_eq!(inclusive.clusters[0].count, 2);
    // The other scans hold no pair at exactly epsilon behind a plane.
    for s in 0..6 {
        assert_eq!(
            process(&scan(s), 1., 1),
            chrono_rs::radar::process(&scan(s), 1., 1),
            "scan {s}"
        );
    }
}
