//! Replay the unmodified ChRandom and GetRandom methods sampled by
//! src/tests/rust/core-random.sh on Linux with libstdc++.
use chrono_rs::distribution::{Distribution, Random};

const DENSITY: [[f64; 2]; 6] = [
    [-3., 0.],
    [-2., 2.],
    [-0.25, 0.],
    [0.125, 0.],
    [1.5, 4.],
    [2., 1.],
];
const WEIGHTS: [[f64; 2]; 6] = [[4., 2.], [-3., 3.], [2.5, 0.], [8., 4.], [0., 1.], [9., 2.]];

#[test]
fn cpp_draws_and_cdfs() {
    let laws = [
        Distribution::constant(-3.5).unwrap(),
        Distribution::uniform(-2.25, 5.75).unwrap(),
        Distribution::normal(-1.25, 2.5).unwrap(),
        Distribution::weibull(1.75, 3.).unwrap(),
        Distribution::zhang(3.25, 1.).unwrap(),
        Distribution::continuum(&DENSITY).unwrap(),
        Distribution::discrete(&WEIGHTS).unwrap(),
    ];
    let (x, continuum) = laws[5].cdf().unwrap();
    let (values, discrete) = laws[6].cdf().unwrap();
    assert_eq!(values, WEIGHTS.map(|pair| pair[0]));
    let mut rows = include_str!("core-random.csv").lines();
    for seed in [0, 5489, 0x9e37_79b9, u32::MAX] {
        let mut direct = Random::new(seed);
        // Each C++ distribution owns its own engine, seeded independently.
        let mut streams = laws.each_ref().map(|_| Random::new(seed));
        for i in 0..=1024 {
            let unit = direct.get();
            let draws =
                core::array::from_fn::<_, 7, _>(|j| laws[j].sample(&mut streams[j]).unwrap());
            if !matches!(i, 0..=9 | 30..=31 | 310..=313 | 622..=625 | 1024) {
                continue;
            }
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 13);
            assert_eq!(row[..3], [f64::from(seed), i as f64, unit]);
            for (j, (draw, expected)) in draws.iter().zip(&row[3..10]).enumerate() {
                if (2..=4).contains(&j) {
                    // log and pow can differ slightly between libm builds.
                    assert!(
                        (draw - expected).abs() <= 3e-14 * expected.abs().max(1.),
                        "seed {seed}, ordinal {i}, law {j}: {draw} vs {expected}"
                    );
                } else {
                    assert_eq!(draw, expected);
                }
            }
            let k = i % 6;
            assert_eq!(row[10..], [x[k], continuum[k], discrete[k]]);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn stream_cache_and_reseed() {
    let mut stream = Random::new(5489);
    let mut other = stream.clone();
    let normal = Distribution::normal(0., 1.).unwrap();
    let scaled = Distribution::normal(3., 2.).unwrap();
    let first = normal.sample(&mut stream).unwrap();
    let second = normal.sample(&mut stream).unwrap();
    assert_eq!(normal.sample(&mut other), Some(first));
    assert_eq!(other.get(), stream.get());
    assert_eq!(scaled.sample(&mut other), Some(2. * second + 3.));
    assert_eq!(other.get(), stream.get());
    normal.sample(&mut stream).unwrap();
    stream.reseed(5489);
    assert_eq!(
        Distribution::constant(7.).unwrap().sample(&mut stream),
        Some(7.)
    );
    assert_eq!(normal.sample(&mut stream), Some(first));
    stream.reseed(0);
    assert_eq!(stream.get(), Random::new(0).get());
}

#[test]
fn normalized_tables_and_exact_bin_boundaries() {
    let d = Distribution::discrete(&[[7., 1.], [-3., 0.], [9., 3.]]).unwrap();
    assert_eq!(d.cdf().unwrap().1, [0.25, 0.25, 1.]);
    assert_eq!(d.quantile(0.), Some(0.));
    assert_eq!(d.quantile(0.25), Some(7.));
    assert_eq!(d.quantile(0.25_f64.next_up()), Some(9.));
    assert_eq!(d.quantile(1.), Some(9.));
    let c = Distribution::continuum(&[[0., 0.], [1., 0.], [2., 4.], [3., 0.], [4., 0.]]).unwrap();
    assert_eq!(c.cdf().unwrap().0, [0.5, 1.5, 2.5, 3.5, 4.]);
    assert_eq!(c.cdf().unwrap().1, [0., 0.5, 1., 1., 1.]);
    assert_eq!(c.quantile(0.), Some(0.));
    assert_eq!(c.quantile(0.25), Some(1.));
    assert_eq!(c.quantile(0.5), Some(1.5));
    assert_eq!(c.quantile(1.), Some(2.5));
    for p in [-1., 1.5, f64::NAN] {
        assert!(c.quantile(p).is_none());
        assert!(d.quantile(p).is_none());
    }
}

#[test]
fn invalid_parameters_do_not_create_a_distribution() {
    assert!(Distribution::constant(f64::NAN).is_none());
    assert!(Distribution::uniform(1., 0.).is_none());
    assert!(Distribution::uniform(-f64::MAX, f64::MAX).is_none());
    assert!(Distribution::normal(0., 0.).is_none());
    assert!(Distribution::weibull(-1., 1.).is_none());
    assert!(Distribution::weibull(1., f64::INFINITY).is_none());
    assert!(Distribution::zhang(1., 1.).is_none());
    assert!(Distribution::zhang(1., -1.).is_none());
    assert!(Distribution::continuum(&[]).is_none());
    assert!(Distribution::continuum(&[[0., 1.]]).is_none());
    assert!(Distribution::continuum(&[[1., 1.], [1., 2.]]).is_none());
    assert!(Distribution::discrete(&[]).is_none());
    for points in [
        [[0., 1.], [1., -1.]],
        [[0., 0.], [1., 0.]],
        [[0., f64::NAN], [1., 1.]],
        [[0., 1.], [f64::INFINITY, 1.]],
        [[0., f64::MAX], [1., f64::MAX]],
    ] {
        assert!(Distribution::continuum(&points).is_none());
        assert!(Distribution::discrete(&points).is_none());
    }
}
