//! The k-d tree of Kdtree.cpp replayed from sensor-kdtree.csv
//! (src/tests/rust/sensor-kdtree.sh): inserts, bounding box, range queries in
//! list order, nearest points, the result cursor and clear. Every value is
//! compared exactly: the C++ and the port do the same f32 operations.

use chrono_rs::sensor::kdtree::{KdResults, KdTree, MAX_KD_NODES};

fn rows() -> Vec<Vec<f64>> {
    include_str!("sensor-kdtree.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn p(r: &[f64]) -> [f32; 3] {
    [r[0] as f32, r[1] as f32, r[2] as f32]
}

fn trees(rows: &[Vec<f64>]) -> [KdTree; 2] {
    let mut trees = [KdTree::new(), KdTree::new()];
    for r in rows.iter().filter(|r| r[0] == 1.) {
        assert!(trees[r[1] as usize].insert(p(&r[3..6]), r[2] as u32));
    }
    trees
}

#[test]
fn queries_match_kdtree_cpp() {
    let rows = rows();
    let trees = trees(&rows);
    let (mut ranges, mut nearest, mut extra) = (0, 0, 0);
    for r in &rows {
        let t = &trees[r.get(1).map_or(0, |&t| t as usize).min(1)];
        match r[0] as u32 {
            2 => assert_eq!(t.bounds(), Some([p(&r[2..5]), p(&r[5..8])]), "{r:?}"),
            3 => {
                let (pos, range) = (p(&r[2..5]), r[5] as f32);
                let compiled = t.nearest_range_with(pos, range, true).unwrap();
                let ids: Vec<f64> = compiled
                    .items()
                    .iter()
                    .map(|&(_, d)| f64::from(d))
                    .collect();
                assert_eq!(compiled.size() as f64, r[6], "{r:?}");
                assert_eq!(ids, r[7..], "{r:?}");
                // The inclusive default finds the same points and those at
                // exactly the range that the strict plane test skips.
                let all = t.nearest_range(pos, range).unwrap();
                for &(q, d) in all.items() {
                    if !ids.contains(&f64::from(d)) {
                        let dist: f32 = (0..3).map(|i| (q[i] - pos[i]) * (q[i] - pos[i])).sum();
                        assert_eq!(dist, range * range, "{r:?} {d}");
                        extra += 1;
                    }
                }
                assert!(ids
                    .iter()
                    .all(|i| all.items().iter().any(|&(_, d)| f64::from(d) == *i)));
                ranges += 1;
            }
            4 => {
                let got = t
                    .nearest(p(&r[2..5]))
                    .map(|n| f64::from(n.item().unwrap().1));
                assert_eq!(got, Some(r[5]), "{r:?}");
                nearest += 1;
            }
            _ => {}
        }
    }
    assert_eq!((ranges, nearest), (158, 284));
    // The strict test of the C++ loses points of this table.
    assert!(extra > 0);
}

#[test]
fn cursor_clear_and_limits() {
    let rows = rows();
    let [mut t, _] = trees(&rows);
    let item = rows.iter().find(|r| r[0] == 6.).unwrap();
    let mut set: KdResults = t.nearest_range_with([0.25, 0.25, 0.], 0.3, true).unwrap();
    assert!(set.advance());
    set.rewind();
    assert_eq!(set.item(), Some((p(&item[2..5]), item[1] as u32)));
    while set.advance() {}
    assert!(set.end() && set.item().is_none() && !set.advance());
    // kd_clear: no result, no nearest point, then one point again.
    t.clear();
    let after: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == 5.).collect();
    assert!(t.is_empty() && t.bounds().is_none());
    assert_eq!(
        t.nearest_range([0.25, 0.25, 0.], 1.).unwrap().size() as f64,
        after[0][2]
    );
    assert_eq!(t.nearest([0.25, 0.25, 0.]).map_or(-1., |_| 0.), after[0][3]);
    assert!(t.insert([1., 2., 3.], 7));
    assert_eq!(
        t.nearest_range([1., 2., 3.], 0.).unwrap().size() as f64,
        after[1][2]
    );
    assert_eq!(
        f64::from(t.nearest([0.25, 0.25, 0.]).unwrap().item().unwrap().1),
        after[1][3]
    );
    // Rejections keep the tree.
    assert!(!t.insert([f32::NAN, 0., 0.], 1) && !t.insert([0., f32::INFINITY, 0.], 1));
    assert!(
        t.nearest_range([0., 0., 0.], f32::NAN).is_none()
            && t.nearest([f32::NAN, 0., 0.]).is_none()
    );
    assert_eq!(t.len(), 1);
    let mut full = KdTree::new();
    // Scattered points keep the tree shallow.
    let mut state = 1u32;
    for i in 0..MAX_KD_NODES {
        let mut next = || {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            (state >> 8) as f32
        };
        assert!(full.insert([next(), next(), next()], i as u32));
    }
    assert!(!full.insert([0.5, 0., 0.], 0));
    assert_eq!(full.len(), MAX_KD_NODES);
}
