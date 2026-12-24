//! `ChCollisionPair` against compiled C++ (src/tests/rust/collision-pair.sh):
//! the default and intersection constructors, `Set` with its float distance,
//! `SwapGeometries` and the four reaction-cache calls.
use chrono_rs::{collision::CollisionPair, math::Vec3};

// Every value is copied or computed with the C++ operations: exact.
const TOL: f64 = 0.;
const CACHE: [f32; 6] = [1.5, -2.25, 3.125, 0.1, -0.2, 0.3];

fn geometry(x: f64) -> Option<usize> {
    (x >= 0.).then_some(x as usize)
}

fn v(x: &[f64]) -> Vec3 {
    Vec3::new(x[0], x[1], x[2])
}

fn state(pair: &CollisionPair) -> Vec<f64> {
    let mut out = vec![
        pair.p1.x, pair.p1.y, pair.p1.z, pair.p2.x, pair.p2.y, pair.p2.z,
    ];
    out.extend(pair.normal.map(f64::from));
    out.push(pair.norm_dist);
    out
}

#[test]
fn collision_pair_matches_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("collision-pair.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 10);
    let mut worst = 0f64;
    for x in &rows {
        assert_eq!(x.len(), 37);
        let (g1, g2, cached) = (geometry(x[1]), geometry(x[2]), x[14] == 1.);
        let mut pair = match x[0] as usize {
            0 => CollisionPair::default(),
            1 => CollisionPair::intersection(g1, g2),
            _ => {
                let normal = [x[9] as f32, x[10] as f32, x[11] as f32];
                CollisionPair::new(
                    g1,
                    g2,
                    v(&x[3..6]),
                    v(&x[6..9]),
                    normal,
                    cached.then_some(CACHE),
                )
                .unwrap()
            }
        };
        let mut actual = vec![
            x[0],
            pair.geo1.map_or(-1., |g| g as f64),
            pair.geo2.map_or(-1., |g| g as f64),
        ];
        actual.extend(state(&pair));
        actual.push(f64::from(u8::from(pair.just_intersection)));
        actual.push(f64::from(u8::from(pair.reactions_cache.is_some())));
        pair.swap_geometries();
        actual.extend(state(&pair));
        // C++ leaves the outputs at their preset -7 without a cache.
        actual.extend(pair.cache_fetch_speed().unwrap_or([-7.; 3]).map(f64::from));
        actual.extend(
            pair.cache_fetch_position()
                .unwrap_or([-7.; 3])
                .map(f64::from),
        );
        assert_eq!(pair.cache_store_speed([10., 20., 30.]), cached);
        assert_eq!(pair.cache_store_position([40., 50., 60.]), cached);
        actual.extend(pair.reactions_cache.unwrap_or([0.; 6]).map(f64::from));
        for (k, (a, e)) in actual.iter().zip(x).enumerate() {
            // Equal infinities are exact.
            let err = if a == e { 0. } else { (a - e).abs() };
            worst = worst.max(err);
            assert!(err <= TOL, "case {} column {k}: {a} != {e}", x[0]);
        }
    }
    eprintln!(
        "collision-pair: {} cases, largest error {worst:e}",
        rows.len()
    );
}

#[test]
fn collision_pair_rejects_without_change() {
    let mut pair = CollisionPair::new(
        Some(1),
        Some(2),
        Vec3::ZERO,
        Vec3::Z,
        [0., 0., 1.],
        Some(CACHE),
    )
    .unwrap();
    let saved = pair;
    let bad = [f64::NAN, f64::INFINITY];
    for x in bad {
        assert!(!pair.set(
            None,
            None,
            Vec3::new(x, 0., 0.),
            Vec3::ZERO,
            [1., 0., 0.],
            None
        ));
        assert_eq!(pair, saved);
    }
    // Finite points whose distance overflows a float give an infinite
    // distance, as the float that Vdot returns.
    let mut far = pair;
    assert!(far.set(None, None, Vec3::ZERO, Vec3::X * 1e300, [1., 0., 0.], None));
    assert_eq!(far.norm_dist, f64::INFINITY);
    assert!(far.set(None, None, Vec3::X * 1e300, Vec3::ZERO, [1., 0., 0.], None));
    assert_eq!(far.norm_dist, f64::NEG_INFINITY);
    // 0 * inf in the dot product.
    assert!(far.set(
        None,
        None,
        Vec3::X * -1e308,
        Vec3::X * 1e308,
        [0., 1., 0.],
        None
    ));
    assert!(far.norm_dist.is_nan());
    assert!(!pair.set(
        None,
        None,
        Vec3::ZERO,
        Vec3::X,
        [f32::INFINITY, 0., 0.],
        None
    ));
    assert!(!pair.set(
        None,
        None,
        Vec3::ZERO,
        Vec3::X,
        [1., 0., 0.],
        Some([f32::NAN; 6])
    ));
    assert_eq!(pair, saved);
    assert!(!pair.cache_store_speed([f32::NAN, 0., 0.]));
    assert!(!pair.cache_store_position([0., f32::INFINITY, 0.]));
    assert_eq!(pair, saved);
    // The intersection constructor reports no points and no cache.
    let hit = CollisionPair::intersection(Some(3), None);
    assert!(hit.just_intersection && hit.reactions_cache.is_none());
    assert_eq!(
        (hit.geo1, hit.geo2, hit.normal),
        (Some(3), None, [1., 0., 0.])
    );
}
