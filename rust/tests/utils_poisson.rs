//! ChSampler, ChPDSampler, ChPDGrid, ChPDLayerSamplerBox and
//! sampleTruncatedDist from src/tests/rust/utils-poisson.sh, with the random
//! engine of libstdc++.
use chrono_rs::math::Vec3;
use chrono_rs::sampling::{
    poisson, poisson_layers, Axis, NormalDistribution, PdGrid, PointVector, RandomEngine, Sampler,
    SamplingType, Volume, MAX_CELLS,
};

/// Largest error of a coordinate, relative to max(1, |C++|): 0 with the
/// C library of the generator; the sine and cosine of another one can differ
/// in the last digit, which grows along a chain of points.
const TOLERANCE: [f64; 2] = [1e-13, 1e-5];

fn rows() -> Vec<Vec<f64>> {
    include_str!("utils-poisson.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn vec3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn volume(kind: f64, [a, b, c]: [f64; 3]) -> Volume {
    let cylinder = |axis| Volume::Cylinder {
        axis,
        radius: a,
        half_height: b,
    };
    match kind as u8 {
        0 => Volume::Box(Vec3::new(a, b, c)),
        1 => Volume::Sphere(a),
        2 => cylinder(Axis::X),
        3 => cylinder(Axis::Y),
        _ => cylinder(Axis::Z),
    }
}

fn compare(actual: &PointVector, expected: &[Vec<f64>], single: bool) -> f64 {
    assert_eq!(actual.len(), expected.len());
    let mut largest = 0f64;
    for (p, e) in actual.iter().zip(expected) {
        for (a, e) in [p.x, p.y, p.z].into_iter().zip(&e[3..]) {
            largest = largest.max((a - e).abs() / e.abs().max(1.));
        }
    }
    assert!(
        largest <= TOLERANCE[usize::from(single)],
        "{largest} in case {}",
        expected[0][1]
    );
    largest
}

#[test]
fn samplers_and_layers_draw_the_points_of_chrono() {
    let rows = rows();
    // C++ keeps one engine for the whole run, and only the Poisson disk
    // sampler sets its seed.
    let mut engine = RandomEngine::new(1);
    let mut sampler: Option<Sampler> = None;
    let (mut calls, mut count, mut largest) = (0, 0, 0f64);
    let mut changed = Vec::new();
    let mut i = 0;
    while i < rows.len() {
        let r = &rows[i];
        if r[0] != 0. && r[0] != 3. {
            i += 1;
            continue;
        }
        let single = r[2] == 1.;
        let result = &rows[i + 1];
        assert_eq!(result[..2], [1., r[1]]);
        let n = result[3] as usize;
        let expected = &rows[i + 2..i + 2 + n];
        i += 2 + n;
        if r[0] == 3. {
            engine = RandomEngine::new(0);
            let points = poisson_layers(vec3(&r[3..]), vec3(&r[6..]), r[9], r[10], single);
            largest = largest.max(compare(&points.unwrap(), expected, single));
            count += n;
            calls += 1;
            continue;
        }
        if r[7] == 0. {
            let s = r[4];
            let new = match r[3] as u8 {
                0 => Sampler::grid(Vec3::new(s, s, s)),
                1 => Sampler::hcp(s),
                _ => {
                    engine = RandomEngine::new(if r[6] < 0. { 0 } else { r[6] as u32 });
                    Sampler::poisson_disk(s, r[5] as u32)
                }
            }
            .unwrap();
            sampler = Some(if single {
                new.in_single_precision()
            } else {
                new
            });
        }
        let sampler = sampler.as_mut().unwrap();
        let shape = volume(r[8], [r[12], r[13], r[14]]);
        let center = vec3(&r[9..]);
        if result[2] == 1. {
            // The documented sampler gives other points here.
            let mut documented = sampler.clone();
            documented.set_compiled_quirks(false);
            let documented = documented.sample(&mut { engine }, center, shape).unwrap();
            let same = documented.len() == n && documented[n - 1] == vec3(&expected[n - 1][3..]);
            if !same {
                changed.push(r[1]);
            }
        }
        sampler.set_compiled_quirks(true);
        let points = sampler.sample(&mut engine, center, shape).unwrap();
        largest = largest.max(compare(&points, expected, single));
        assert_eq!(engine.state(), result[4] as u32, "engine of case {}", r[1]);
        if result[2] == 0. {
            // Without the compiled behaviour the points are the same.
            let mut plain = sampler.clone();
            plain.set_compiled_quirks(false);
            if r[3] == 2. {
                let seed = if r[6] < 0. { 0 } else { r[6] as u32 };
                let again = plain.sample(&mut RandomEngine::new(seed), center, shape);
                assert_eq!(again.as_ref(), Some(&points));
                if !single && r[5] == 30. {
                    let once = poisson(center, shape, r[4], u64::from(seed));
                    assert_eq!(once, Some(points));
                }
            }
        }
        count += n;
        calls += 1;
    }
    println!("{calls} calls, {count} points, largest error {largest:e}");
    assert_eq!(calls, 42);
    // The second call of the cases 11 and 27 is too far from the first one to
    // meet its points.
    assert_eq!(changed, [12., 13., 28., 29.]);
}

#[test]
fn truncated_distributions_draw_the_values_of_chrono() {
    let mut count = 0;
    for r in rows().iter().filter(|r| r[0] == 4.) {
        let mut engine = RandomEngine::new(r[2] as u32);
        let [mean, stddev, min, max] = [r[3], r[4], r[5], r[6]];
        let values: Vec<f64> = if r[1] == 1. {
            let mut d = NormalDistribution::<f32>::new(mean as f32, stddev as f32).unwrap();
            (0..40)
                .map(|_| {
                    d.sample_truncated(&mut engine, min as f32, max as f32)
                        .unwrap()
                        .into()
                })
                .collect()
        } else {
            let mut d = NormalDistribution::<f64>::new(mean, stddev).unwrap();
            (0..40)
                .map(|_| d.sample_truncated(&mut engine, min, max).unwrap())
                .collect()
        };
        for (a, e) in values.iter().zip(&r[7..]) {
            // Largest error 0.
            assert!((a - e).abs() <= if r[1] == 1. { 1e-6 } else { 1e-14 });
        }
        assert_eq!(values.len(), r.len() - 7);
        count += 1;
    }
    assert_eq!(count, 4);
    // No value of the distribution lies in the range.
    let mut d = NormalDistribution::<f64>::new(0., 1.).unwrap();
    let mut engine = RandomEngine::new(0);
    assert_eq!(d.sample_truncated(&mut engine, 50., 51.), None);
    assert_eq!(NormalDistribution::<f64>::new(0., -1.), None);
    assert_eq!(NormalDistribution::<f32>::new(f32::NAN, 1.), None);
}

#[test]
fn separation_of_a_grid_changes_with_the_spacing() {
    for r in rows().iter().filter(|r| r[0] == 5.) {
        for quirks in [false, true] {
            let mut s = match r[1] as u8 {
                0 => Sampler::grid(Vec3::new(0.25, 0.25, 0.25)),
                1 => Sampler::hcp(0.25),
                _ => Sampler::poisson_disk(0.25, 30),
            }
            .unwrap();
            let kinds = [
                SamplingType::RegularGrid,
                SamplingType::HcpPack,
                SamplingType::PoissonDisk,
            ];
            assert_eq!(s.kind(), kinds[r[1] as usize]);
            s.set_compiled_quirks(quirks);
            assert_eq!(s.separation(), r[2]);
            assert!(s.set_separation(0.5));
            assert_eq!(s.separation(), if quirks { r[3] } else { 0.5 });
            assert_eq!(s.spacing(), Vec3::new(0.5, 0.5, 0.5));
            for bad in [0., -1., f64::NAN, f64::INFINITY] {
                assert!(!s.set_separation(bad));
            }
            assert_eq!(s.spacing().x, 0.5);
            let points = s
                .sample(
                    &mut RandomEngine::new(0),
                    Vec3::X,
                    Volume::Box(Vec3::new(1., 1., 1.)),
                )
                .unwrap();
            let sum: f64 = points.iter().map(|p| p.x).sum();
            assert!((sum - r[4]).abs() < 1e-12);
        }
    }
    let uneven = Sampler::grid(Vec3::new(1., 2., 3.)).unwrap();
    assert_eq!((uneven.separation(), uneven.spacing().z), (1., 3.));
}

#[test]
fn pd_grid_holds_one_point_in_each_cell() {
    let rows = rows();
    let r = rows.iter().find(|r| r[0] == 6.).unwrap();
    let cells = [[0, 0, 1], [1, 2, 3], [1, 0, 3], [3, 4, 5], [0, 0, 0]];
    for quirks in [false, true] {
        let mut grid = PdGrid::default();
        assert!(grid.resize([3, 4, 5], quirks));
        assert!(grid.set_cell_point([0, 0, 1], Vec3::new(1., 2., 3.)));
        assert!(grid.set_cell_point([1, 2, 3], Vec3::new(4., 5., 6.)));
        assert_eq!(grid.cell_point([1, 2, 3]), Some(Vec3::new(4., 5., 6.)));
        assert!(!grid.set_cell_point([3, 0, 0], Vec3::X));
        assert!(!grid.resize([MAX_CELLS, 2, 1], quirks));
        assert!(!grid.resize([usize::MAX, 2, 1], quirks));
        assert_eq!(grid.dim_x(), 3);
        assert!(grid.resize([4, 5, 6], quirks));
        assert_eq!(
            [grid.dim_x(), grid.dim_y(), grid.dim_z()].map(|n| n as f64),
            r[1..4]
        );
        for (cell, e) in cells.into_iter().zip(r[4..24].chunks(4)) {
            let expected = (quirks && e[3] == 0.).then(|| vec3(e));
            assert_eq!(grid.cell_point(cell), expected, "{cell:?}");
            assert_eq!(grid.is_cell_empty(cell), expected.is_none());
        }
        assert!(grid.is_cell_empty([-1, 0, 0]) && r[24] == 1.);
        assert!(grid.is_cell_empty([0, 5, 0]) && r[25] == 1.);
    }
}

#[test]
fn rejected_samples_leave_the_engine() {
    let engine = RandomEngine::new(3);
    let mut e = engine;
    for (separation, ppi) in [(0., 30), (-1., 30), (f64::NAN, 30), (0.1, 0), (0.1, 65537)] {
        assert!(Sampler::poisson_disk(separation, ppi).is_none());
    }
    let mut s = Sampler::poisson_disk(1e-3, 30).unwrap();
    for bad in [
        Volume::Box(Vec3::new(1., 1., 1.)), // 5e9 cells
        Volume::Sphere(-1.),
        Volume::Sphere(f64::NAN),
    ] {
        assert!(s.sample(&mut e, Vec3::ZERO, bad).is_none());
    }
    // The attempts for each point count with the cells: 65536 of them for
    // 20^3 cells would need minutes.
    let mut s = Sampler::poisson_disk(0.19, 1 << 16).unwrap();
    let unit = Volume::Box(Vec3::new(1., 1., 1.));
    assert!(s.sample(&mut e, Vec3::ZERO, unit).is_none());
    assert_eq!(e, engine);
    let half = Vec3::new(1., 1., 1.);
    assert!(poisson_layers(Vec3::ZERO, half, 0., 1.02, false).is_none());
    assert!(poisson_layers(Vec3::ZERO, half, 1e-4, 1.02, false).is_none());
    assert!(poisson_layers(Vec3::ZERO, half, 0.1, f64::NAN, true).is_none());
}
