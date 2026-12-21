//! Public parameter and table getters from src/tests/rust/core-random-parameters.sh.
use chrono_rs::distribution::{Distribution, Random};

#[test]
fn chrono_parameters_and_seed_conversion() {
    let mut rows = include_str!("core-random-parameters.csv").lines();
    let mut stream = Random::new(0);
    let cases = [
        [0.875, 0., 1., 1., 1., 3.25, 1.],
        [1.75, -1.25, 2.5, 1.75, 3., 2.25, 0.3],
        [5489.125, 8., 0.25, 0.5, 17.5, 1.7, 0.125],
        [4294967295.75, -32., 1e-5, 12., 0.01, 1.25e-8, 0.],
    ];
    for (index, [seed, mean, deviation, shape, scale, average, minimum]) in
        cases.into_iter().enumerate()
    {
        assert!(stream.set_seed(seed));
        let (mean, dev) = Distribution::normal(mean, deviation)
            .unwrap()
            .normal_parameters()
            .unwrap();
        let (shape, scale) = Distribution::weibull(shape, scale)
            .unwrap()
            .weibull_parameters()
            .unwrap();
        let (avg, min) = Distribution::zhang(average, minimum)
            .unwrap()
            .zhang_parameters()
            .unwrap();
        let k = (index + 1) as f64;
        let mut density = [
            [-3., 0.],
            [-2., 2.],
            [-0.25, 0.],
            [0.125, 0.],
            [1.5, 3. * k],
            [2., 1.],
        ];
        let mut weights = [
            [4., 2.],
            [-3., 3.],
            [2.5, 0.],
            [4., 4.],
            [0., 1.],
            [9., 2. * k],
        ];
        let c = Distribution::continuum(&density).unwrap();
        let d = Distribution::discrete(&weights).unwrap();
        density.fill([0., 0.]);
        weights.fill([0., 0.]);
        let (x, y) = c.cdf().unwrap();
        let (_, discrete) = d.cdf().unwrap();
        for i in 0..6 {
            let [u, v] = c.probability_points().unwrap()[i];
            let [p, q] = d.probability_points().unwrap()[i];
            let actual = [
                index as f64,
                seed,
                i as f64,
                stream.get(),
                mean,
                dev,
                shape,
                scale,
                avg,
                min,
                u,
                v,
                x[i],
                y[i],
                p,
                q,
                discrete[i],
            ];
            let expected = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(actual.as_slice(), expected);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn getters_and_failed_seeds_preserve_normal_cache() {
    let mut stream = Random::new(12);
    let normal = Distribution::normal(0., 1.).unwrap();
    let first = normal.sample(&mut stream);
    let mut expected = stream.clone();
    assert!(normal.weibull_parameters().is_none());
    assert!(normal.zhang_parameters().is_none());
    assert!(normal.probability_points().is_none());
    assert!(Distribution::uniform(0., 1.)
        .unwrap()
        .normal_parameters()
        .is_none());
    for seed in [-0.1, 4294967296., f64::INFINITY, f64::NAN] {
        assert!(!stream.set_seed(seed));
    }
    assert_eq!(normal.sample(&mut stream), normal.sample(&mut expected));
    assert_eq!(stream.get(), expected.get());
    normal.sample(&mut stream).unwrap();
    assert!(stream.set_seed(12.99));
    assert_eq!(normal.sample(&mut stream), first);
}
