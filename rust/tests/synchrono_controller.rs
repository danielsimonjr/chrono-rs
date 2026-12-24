//! SynControllerFunctions against the C++ functions (synchrono-controller.csv,
//! src/tests/rust/synchrono-controller.sh). The MAP and SPAT messages are
//! rebuilt with the same AddLane and SetColor calls as the generator.
use chrono_rs::math::Vec3;
use chrono_rs::synchrono::lanes::*;
use chrono_rs::synchrono::messages::*;

const CSV: &str = include_str!("synchrono-controller.csv");
/// Closed-form arithmetic in the same operation order: about 1e-11 absolute.
const TOL: f64 = 1e-11;

fn vec(f: &[f64]) -> Vec3 {
    Vec3::new(f[0], f[1], f[2])
}

fn lane(width: f64, a: [f64; 3], b: [f64; 3]) -> ApproachLane {
    ApproachLane {
        width,
        control_points: vec![a, b],
    }
}

fn map() -> MapState {
    let mut m = MapState::default();
    m.add_lane(0, 0, lane(2., [10., 0., 0.], [0., 0., 0.]))
        .unwrap();
    m.add_lane(0, 0, lane(2., [10., 3., 0.], [0., 3., 0.]))
        .unwrap();
    m.add_lane(0, 1, lane(1.5, [0., 10., 0.], [0., 20., 0.]))
        .unwrap();
    m.add_lane(1, 0, lane(4., [50., 50., 0.], [60., 60., 0.]))
        .unwrap();
    m.add_lane(1, 0, lane(4., [10., 1.5, 0.], [0., 1.5, 0.]))
        .unwrap();
    m.add_lane(2, 1, lane(1., [-5., -5., 0.], [-5., -15., 0.]))
        .unwrap();
    m
}

fn spat() -> SpatState {
    let mut s = SpatState::default();
    s.set_color(0, 0, 0, GREEN);
    s.set_color(0, 0, 1, YELLOW);
    s.set_color(0, 1, 0, RED);
    s.set_color(1, 0, 1, GREEN);
    s.set_color(0, 0, 1, GREEN);
    for color in [YELLOW, GREEN] {
        s.lanes.push(SpatLane {
            intersection: 2,
            approach: 2,
            lane: 2,
            color,
        });
    }
    s
}

/// A C++ value, NaN for a degenerate shape.
fn close(rust: Option<f64>, cpp: f64, worst: &mut f64) {
    match rust {
        None => assert!(cpp.is_nan(), "C++ {cpp}, Rust None"),
        Some(r) => {
            let e = (r - cpp).abs();
            assert!(e <= TOL, "{r} vs {cpp}");
            *worst = worst.max(e);
        }
    }
}

#[test]
fn lane_functions_match_the_cpp_functions() {
    let (map, spat) = (map(), spat());
    let rule = LaneMatch::CompiledQuirks;
    let mut worst = 0f64;
    let mut kinds = std::collections::BTreeMap::new();
    for row in CSV.lines() {
        let (kind, rest) = row.split_once(',').unwrap();
        let f: Vec<f64> = rest.split(',').map(|x| x.parse().unwrap()).collect();
        *kinds.entry(kind).or_insert(0) += 1;
        match kind {
            "line" => close(
                distance_to_line(vec(&f), vec(&f[3..]), vec(&f[6..])),
                f[9],
                &mut worst,
            ),
            "box" => {
                let inside = is_inside_box(vec(&f), vec(&f[3..]), vec(&f[6..]), f[9]);
                assert_eq!(inside, f[10] == 1., "{row}");
            }
            "bary" => {
                let b = barycentric(vec(&f), vec(&f[3..]), vec(&f[6..]), vec(&f[9..]));
                for k in 0..3 {
                    close(b.map(|b| b[k]), f[12 + k], &mut worst);
                }
            }
            "quad" => {
                let inside = is_inside_quad(
                    vec(&f),
                    vec(&f[3..]),
                    vec(&f[6..]),
                    vec(&f[9..]),
                    vec(&f[12..]),
                );
                assert_eq!(inside, f[15] == 1., "{row}");
            }
            "approach" => {
                let hit = approach_lane(&map.intersections[0][f[0] as usize], vec(&f[1..]), rule);
                assert_eq!(hit.is_some(), f[4] == 1., "{row}");
                // The C++ in/out arguments keep -7 and -1 when nothing matches.
                let (lane, distance) = hit.map_or((-7., -1.), |(l, d)| (l as f64, d));
                assert_eq!(lane, f[5], "{row}");
                close(Some(distance), f[6], &mut worst);
            }
            "map" => {
                let hit = map_lane(&map, vec(&f), rule);
                assert_eq!(hit.is_some(), f[3] == 1., "{row}");
                let got = hit.map_or([-7., -8., -9., -1.], |h| {
                    [
                        h.lane as f64,
                        h.approach as f64,
                        h.intersection as f64,
                        h.distance,
                    ]
                });
                assert_eq!(&got[..3], &f[4..7], "{row}");
                close(Some(got[3]), f[7], &mut worst);
            }
            "spat" => {
                let [i, a, l] = [f[0], f[1], f[2]].map(|x| x as i32);
                assert_eq!(
                    f64::from(lane_color(&spat, i, a, l).unwrap_or(RED)),
                    f[3],
                    "{row}"
                );
            }
            _ => panic!("{row}"),
        }
    }
    let counts: Vec<_> = kinds.into_iter().collect();
    assert_eq!(
        counts,
        [
            ("approach", 24),
            ("bary", 5),
            ("box", 16),
            ("line", 8),
            ("map", 12),
            ("quad", 14),
            ("spat", 8)
        ]
    );
    println!(
        "synchrono-controller: {} rows, largest error {worst:e}",
        CSV.lines().count()
    );
}

#[test]
fn documented_rule_tests_half_the_width() {
    let map = map();
    // 1.2 m beside the 2 m lane (0, 0, 0): inside the compiled box only. The
    // documented rule finds the 4 m lane 0.3 m away in intersection 1 instead.
    let p = Vec3::new(5., 1.2, 0.);
    let at = |rule| map_lane(&map, p, rule).map(|h| (h.intersection, h.approach, h.lane));
    assert_eq!(at(LaneMatch::CompiledQuirks), Some((0, 0, 0)));
    assert_eq!(at(LaneMatch::Documented), Some((1, 0, 1)));
    assert_eq!(
        map_lane(&map, Vec3::new(5., 4.2, 0.), LaneMatch::Documented),
        None
    );
    assert!(map_lane(&map, Vec3::new(5., 4.2, 0.), LaneMatch::CompiledQuirks).is_some());
    let hit = map_lane(&map, Vec3::new(5., 0.5, 0.), LaneMatch::Documented).unwrap();
    assert_eq!((hit.intersection, hit.approach, hit.lane), (0, 0, 0));
    assert_eq!(lane_color(&spat(), 1, 0, 0), None);
    assert_eq!(lane_color(&spat(), 2, 2, 2), Some(YELLOW));
}
