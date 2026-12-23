//! DBSCAN of chrono_sensor/utils/Dbscan.cpp over the kd-tree of
//! chrono_sensor/utils/Kdtree.cpp, in f32 as compiled.
//!
//! The order of the members of a cluster follows the C++ exactly: the tree is
//! built in insertion order without balancing, a range query visits a node,
//! then its near side, then its far side, and returns its hits in reverse
//! visit order, because `rlist_insert` prepends them. Explicit stacks replace
//! the recursion of the C++, which a sorted input turns into a chain as deep
//! as the input is long.
//!
//! An unbalanced tree makes a query linear in the point count, so an input in
//! scan order can cost the C++ a time quadratic in its size: a sorted chain of
//! 16,400 points, or a wall of 2^17 returns over 16 bodies, passes 2^28 node
//! visits. Past [VISIT_LIMIT] the clusters come from a grid instead, which
//! finds the same core points, clusters and cluster numbers, but lists the
//! members of a cluster in input order.
//!
//! Kdtree.cpp tests a distance with `dist_sq <= range * range` but prunes the
//! far side of a splitting plane with `fabs(dx) < range` (Kdtree.cpp:146
//! against :156), so a neighbour at exactly the range behind a plane is lost
//! while the same pair seen from the other point is found. The neighbour
//! relation of the compiled tree is not symmetric, and a point outside
//! every range changes the clusters: P = (0, 0, 0) and Q = (-1, 0, 0) at
//! epsilon 1 form one cluster, but with A = (0, 5, 5) added Q drops out.
//! Kdtree.h documents no range rule; the inclusive distance test of
//! Kdtree.cpp:146 is the default, and the far side is searched while
//! `|dx| <= range`. `compiled_quirks` gives the result of the compiled tree.
use std::collections::HashMap;

/// Node visits that one call may spend in the tree before the grid takes over.
pub const VISIT_LIMIT: u64 = 1 << 28;

/// Distance tests that the grid may spend. The calls with more return `None`.
pub const CHECK_LIMIT: u64 = 1 << 32;

/// Why the tree stopped.
enum Stop {
    Visits,
    Memory,
}

const NONE: u32 = u32::MAX;

/// `struct kdtree` with one node per point. Node `i` holds point `i`.
struct Tree<'a> {
    points: &'a [[f32; 3]],
    dir: Vec<u8>,
    left: Vec<u32>,
    right: Vec<u32>,
    visits: u64,
    limit: u64,
}

/// One range query of [Tree::range].
#[derive(Clone, Copy)]
struct Query {
    pos: [f32; 3],
    range: f32,
    compiled: bool,
}

impl<'a> Tree<'a> {
    /// `kd_create` and one `kd_insert` per point in order. A coordinate
    /// below the one of a node goes left, an equal or larger one right.
    fn new(points: &'a [[f32; 3]], limit: u64) -> Result<Self, Stop> {
        let n = points.len();
        let mut tree = Tree {
            points,
            dir: Vec::new(),
            left: Vec::new(),
            right: Vec::new(),
            visits: 0,
            limit,
        };
        for v in [&mut tree.left, &mut tree.right] {
            v.try_reserve_exact(n).map_err(|_| Stop::Memory)?;
            v.resize(n, NONE);
        }
        tree.dir.try_reserve_exact(n).map_err(|_| Stop::Memory)?;
        tree.dir.resize(n, 0);
        for i in 1..n {
            let p = points[i];
            let mut node = 0;
            loop {
                let d = usize::from(tree.dir[node]);
                let child = if p[d] < points[node][d] {
                    &mut tree.left[node]
                } else {
                    &mut tree.right[node]
                };
                if *child == NONE {
                    *child = i as u32;
                    tree.dir[i] = ((d + 1) % 3) as u8;
                    break;
                }
                node = *child as usize;
                // Insertion walks the same chains as the queries.
                tree.visits += 1;
                if tree.visits > tree.limit {
                    return Err(Stop::Visits);
                }
            }
        }
        Ok(tree)
    }

    /// `kd_nearest_range` without ordering: the points within `range` of `pos`
    /// (squared distance at most `range * range` in f32) in the order of the
    /// result list, which is the reverse of the visit order. The far side of
    /// a plane is searched while `|dx| <= range`, or `|dx| < range` with
    /// `compiled` as Kdtree.cpp:156.
    fn range(
        &mut self,
        query: Query,
        stack: &mut Vec<u32>,
        hits: &mut Vec<u32>,
    ) -> Result<(), Stop> {
        let Query {
            pos,
            range,
            compiled,
        } = query;
        hits.clear();
        stack.clear();
        if self.points.is_empty() {
            return Ok(());
        }
        stack.push(0);
        while let Some(node) = stack.pop() {
            self.visits += 1;
            if self.visits > self.limit {
                return Err(Stop::Visits);
            }
            let n = node as usize;
            let q = self.points[n];
            let mut dist_sq = 0f32;
            for i in 0..3 {
                dist_sq += (q[i] - pos[i]) * (q[i] - pos[i]);
            }
            if dist_sq <= range * range {
                hits.push(node);
            }
            let d = usize::from(self.dir[n]);
            let dx = pos[d] - q[d];
            let (near, far) = if dx <= 0. {
                (self.left[n], self.right[n])
            } else {
                (self.right[n], self.left[n])
            };
            // The far side waits until the whole near side is done.
            let reach = if compiled {
                dx.abs() < range
            } else {
                dx.abs() <= range
            };
            if reach && far != NONE {
                stack.push(far);
            }
            if near != NONE {
                stack.push(near);
            }
        }
        hits.reverse();
        Ok(())
    }
}

/// `DBSCAN::Run(points, epsilon, minimum)` followed by `getClusters()`. A
/// point is a core point with at least `minimum` other points within
/// `epsilon`, duplicates included. Only core points join a cluster: the
/// seed first, then the core points in the order of the breadth-first
/// search. Clusters are numbered by their seed in input order.
///
/// An empty input or a zero minimum gives no cluster, as the C++ that
/// returns FAILED. Past [VISIT_LIMIT] the members of each cluster are in
/// input order (see the module). Returns `None` for a non-finite coordinate
/// or epsilon, when memory runs out, or when the grid passes [CHECK_LIMIT].
///
/// The range is inclusive on both sides of a splitting plane; [run_with]
/// with `compiled_quirks` gives the C++ tree, which drops a neighbour at
/// exactly epsilon behind a plane.
pub fn run(points: &[[f32; 3]], epsilon: f32, minimum: u32) -> Option<Vec<Vec<u32>>> {
    run_with(points, epsilon, minimum, false)
}

/// [run], or the compiled range test of Kdtree.cpp:156 with
/// `compiled_quirks` (see the module). Past [VISIT_LIMIT] both use the
/// inclusive grid.
pub fn run_with(
    points: &[[f32; 3]],
    epsilon: f32,
    minimum: u32,
    compiled_quirks: bool,
) -> Option<Vec<Vec<u32>>> {
    run_limited(points, epsilon, minimum, compiled_quirks, VISIT_LIMIT)
}

/// [run_with] with another visit limit.
fn run_limited(
    points: &[[f32; 3]],
    epsilon: f32,
    minimum: u32,
    compiled: bool,
    limit: u64,
) -> Option<Vec<Vec<u32>>> {
    let n = points.len();
    if !epsilon.is_finite() || points.iter().flatten().any(|c| !c.is_finite()) || n >= NONE as usize
    {
        return None;
    }
    if n == 0 || minimum < 1 {
        return Some(Vec::new());
    }
    match tree_run(points, epsilon, minimum, compiled, limit) {
        Ok(clusters) => Some(clusters),
        Err(Stop::Visits) => grid(points, epsilon, minimum),
        Err(Stop::Memory) => None,
    }
}

/// [run] over the tree of Kdtree.cpp, for a non-empty input.
fn tree_run(
    points: &[[f32; 3]],
    epsilon: f32,
    minimum: u32,
    compiled: bool,
    limit: u64,
) -> Result<Vec<Vec<u32>>, Stop> {
    let n = points.len();
    let memory = |_| Stop::Memory;
    let mut tree = Tree::new(points, limit)?;
    let query = |pos| Query {
        pos,
        range: epsilon,
        compiled,
    };
    let mut visited = Vec::new();
    visited.try_reserve_exact(n).map_err(memory)?;
    visited.resize(n, false);
    // `borderset` is cleared for every point of the main loop: a mark equal to
    // the current generation means membership.
    let mut border = Vec::new();
    border.try_reserve_exact(n).map_err(memory)?;
    border.resize(n, 0u32);
    let mut queue = std::collections::VecDeque::new();
    queue.try_reserve_exact(n).map_err(memory)?;
    let (mut stack, mut hits, mut more) = (Vec::new(), Vec::new(), Vec::new());
    for v in [&mut stack, &mut hits, &mut more] {
        v.try_reserve_exact(n).map_err(memory)?;
    }
    let mut result: Vec<Vec<u32>> = Vec::new();
    let enough =
        |hits: &[u32], pid: u32| hits.iter().filter(|&&p| p != pid).count() >= minimum as usize;
    for pid in 0..n as u32 {
        let generation = pid + 1;
        if visited[pid as usize] {
            continue;
        }
        visited[pid as usize] = true;
        tree.range(query(points[pid as usize]), &mut stack, &mut hits)?;
        if !enough(&hits, pid) {
            continue;
        }
        result.try_reserve(1).map_err(memory)?;
        let mut members = vec![pid];
        border[pid as usize] = generation;
        queue.clear();
        for &p in hits.iter().filter(|&&p| p != pid) {
            queue.push_back(p);
            border[p as usize] = generation;
        }
        while let Some(p) = queue.pop_front() {
            if visited[p as usize] {
                continue;
            }
            visited[p as usize] = true;
            tree.range(query(points[p as usize]), &mut stack, &mut more)?;
            if enough(&more, p) {
                members.try_reserve(1).map_err(memory)?;
                members.push(p);
                for &q in more.iter().filter(|&&q| q != p) {
                    if border[q as usize] != generation {
                        queue.push_back(q);
                        border[q as usize] = generation;
                    }
                }
            }
        }
        result.push(members);
    }
    Ok(result)
}

/// The f32 test of `find_nearest`: squared distance at most `range * range`.
fn within(a: [f32; 3], b: [f32; 3], range: f32) -> bool {
    let mut dist_sq = 0f32;
    for i in 0..3 {
        dist_sq += (a[i] - b[i]) * (a[i] - b[i]);
    }
    dist_sq <= range * range
}

/// The clusters of [run] from a grid of cubes with an edge of half the
/// epsilon, for a non-empty input, with the members in input order.
///
/// Two points of one cube are closer than epsilon, so a cube with more than
/// `minimum` points holds core points only, and the core points of one cube
/// belong to one cluster. A point of another cube counts its neighbors in
/// the 125 cubes around it until it has `minimum`. Two cubes join when a
/// pair of their core points passes the test of `find_nearest`. A cluster
/// takes the number of its first core point, as the seed order of the C++
/// gives it. The range is inclusive, as the default tree; the compiled tree
/// skips a point at exactly epsilon behind a splitting plane.
fn grid(points: &[[f32; 3]], epsilon: f32, minimum: u32) -> Option<Vec<Vec<u32>>> {
    let n = points.len();
    let edge = f64::from(epsilon) / 2.;
    let mut cells: Vec<([i64; 3], u32)> = Vec::new();
    cells.try_reserve_exact(n).ok()?;
    for (i, p) in points.iter().enumerate() {
        let mut key = [0i64; 3];
        for k in 0..3 {
            let c = (f64::from(p[k]) / edge).floor();
            // Beyond 2^52 neighbouring cubes would share an index.
            if c.abs() >= 4_503_599_627_370_496. {
                return None;
            }
            key[k] = c as i64;
        }
        cells.push((key, i as u32));
    }
    cells.sort_unstable();
    // The cubes in key order: their key and the range of their points.
    let mut cubes: Vec<([i64; 3], usize, usize)> = Vec::new();
    let mut index = HashMap::new();
    for (start, chunk) in cells.chunk_by(|a, b| a.0 == b.0).scan(0, |at, c| {
        let start = *at;
        *at += c.len();
        Some((start, c))
    }) {
        index.insert(chunk[0].0, cubes.len());
        cubes.push((chunk[0].0, start, start + chunk.len()));
    }
    let mut checks = 0u64;
    let index = &index;
    let near = |key: [i64; 3]| {
        (0..125).filter_map(move |o: i64| {
            let k = [
                key[0] + o / 25 - 2,
                key[1] + o / 5 % 5 - 2,
                key[2] + o % 5 - 2,
            ];
            index.get(&k).copied()
        })
    };
    // Core points.
    let mut core = Vec::new();
    core.try_reserve_exact(n).ok()?;
    core.resize(n, false);
    for &(key, start, end) in &cubes {
        let dense = end - start > minimum as usize;
        for &(_, i) in &cells[start..end] {
            if dense {
                core[i as usize] = true;
                continue;
            }
            let mut count = 0;
            'count: for c in near(key) {
                for &(_, j) in &cells[cubes[c].1..cubes[c].2] {
                    checks += 1;
                    if j != i && within(points[j as usize], points[i as usize], epsilon) {
                        count += 1;
                        if count >= minimum {
                            core[i as usize] = true;
                            break 'count;
                        }
                    }
                }
            }
            if checks > CHECK_LIMIT {
                return None;
            }
        }
    }
    // Union of the cubes that hold core points.
    let mut parent: Vec<usize> = (0..cubes.len()).collect();
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    let cores = |c: usize| {
        cells[cubes[c].1..cubes[c].2]
            .iter()
            .map(|&(_, i)| i as usize)
            .filter(|&i| core[i])
    };
    for (a, &(key, ..)) in cubes.iter().enumerate() {
        if cores(a).next().is_none() {
            continue;
        }
        for b in near(key).filter(|&b| b > a) {
            if find(&mut parent, a) == find(&mut parent, b) {
                continue;
            }
            let joined = cores(a).any(|i| {
                cores(b).any(|j| {
                    checks += 1;
                    within(points[j], points[i], epsilon)
                })
            });
            if checks > CHECK_LIMIT {
                return None;
            }
            if joined {
                let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
                parent[ra] = rb;
            }
        }
    }
    // Clusters numbered by their first core point, members in input order.
    let mut cube_of = Vec::new();
    cube_of.try_reserve_exact(n).ok()?;
    cube_of.resize(n, 0);
    for (c, &(_, start, end)) in cubes.iter().enumerate() {
        for &(_, i) in &cells[start..end] {
            cube_of[i as usize] = c;
        }
    }
    let mut number = HashMap::new();
    let mut result: Vec<Vec<u32>> = Vec::new();
    for i in (0..n).filter(|&i| core[i]) {
        let root = find(&mut parent, cube_of[i]);
        let k = *number.entry(root).or_insert_with(|| {
            result.push(Vec::new());
            result.len() - 1
        });
        result[k].try_reserve(1).ok()?;
        result[k].push(i as u32);
    }
    Some(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn border_points_stay_out_and_order_follows_the_tree() {
        // Points 0..4 on a line 0.5 apart, then 5..8 on a second line.
        let mut line: Vec<[f32; 3]> = (0..9)
            .map(|i| [0.5 * (i % 5) as f32, (i / 5) as f32, 0.])
            .collect();
        line.push([0.5, 0., 0.]);
        assert_eq!(
            run(&line, 0.5, 1).unwrap(),
            [vec![0, 9, 1, 2, 3, 4], vec![5, 6, 7, 8]]
        );
        // The ends 0, 4, 5 and 8 have one neighbor only.
        assert_eq!(
            run(&line, 0.5, 2).unwrap(),
            [vec![0, 9, 1, 2, 3], vec![6, 7]]
        );
        // The compiled tree: point 7 does not see point 8 at exactly 0.5
        // behind the plane x = 1.5 of point 3, so the second line splits.
        assert_eq!(
            run_with(&line, 0.5, 1, true).unwrap(),
            [vec![0, 9, 1, 2, 3, 4], vec![5, 6, 7], vec![8]]
        );
        assert_eq!(
            run_with(&line, 0.5, 2, true).unwrap(),
            [vec![0, 9, 1, 2, 3], vec![6]]
        );
        assert!(run(&line, 0.5, 0).unwrap().is_empty());
        assert!(run(&[], 1., 1).unwrap().is_empty());
    }

    #[test]
    fn a_sorted_chain_past_the_visit_limit_keeps_the_clusters() {
        // Insertion alone walks n²/2 nodes of the chain, above a limit of
        // 2^16 visits; the real limit of 2^28 needs n = 2^15 the same way.
        let (n, limit) = (1 << 10, 1 << 16);
        let chain: Vec<[f32; 3]> = (0..n).map(|i| [0.5 * i as f32, 0., 0.]).collect();
        let all: Vec<u32> = (0..n as u32).collect();
        for compiled in [false, true] {
            let run = |eps, min| run_limited(&chain, eps, min, compiled, limit).unwrap();
            assert_eq!(run(0.5, 1), std::slice::from_ref(&all));
            // The two ends have one neighbor only.
            assert_eq!(run(0.5, 2), [all[1..n - 1].to_vec()]);
            assert!(run(0.25, 1).is_empty());
        }
        // Below the limit the tree gives the same cluster.
        let short = &chain[..300];
        assert_eq!(
            run_limited(short, 0.5, 1, false, limit).unwrap()[0].len(),
            300
        );
        assert!(Tree::new(&chain, limit).is_err());
        assert!(Tree::new(short, limit).is_ok());
        assert_eq!(VISIT_LIMIT, 1 << 28);
    }

    #[test]
    fn a_point_at_epsilon_behind_a_plane_is_in_range_by_default() {
        // Kdtree.cpp tests distances with <= but prunes the far side with
        // fabs(dx) < range: the query of point 2 skips point 1 at exactly
        // epsilon behind the plane x = 0 of point 0, while point 1 sees point
        // 2. The compiled DBSCAN gives the cluster [1] only; the documented
        // inclusive range and the grid give both points.
        let points = [[0., 5., 5.], [0., 0., 0.], [-1., 0., 0.]];
        assert_eq!(run_with(&points, 1., 1, true).unwrap(), [vec![1]]);
        assert_eq!(run(&points, 1., 1).unwrap(), [vec![1, 2]]);
        assert_eq!(grid(&points, 1., 1).unwrap(), [vec![1, 2]]);
        // One float step more on the plane distance: both modes lose it.
        let beyond = [[0., 5., 5.], [0., 0., 0.], [-1.000_000_1, 0., 0.]];
        for compiled in [false, true] {
            assert!(run_with(&beyond, 1., 1, compiled).unwrap().is_empty());
        }
        // The same pair on the near side of the plane: both modes keep it.
        let near = [[0., 5., 5.], [-1., 0., 0.], [0., 0., 0.]];
        for compiled in [false, true] {
            assert_eq!(run_with(&near, 1., 1, compiled).unwrap().len(), 1);
        }
    }

    #[test]
    fn queries_that_pass_the_visit_limit_take_the_grid() {
        // Insertion stays below the limit; only the range queries pass it,
        // so the check inside `range` decides, and the grid lists members
        // in input order where the tree does not.
        let mut line: Vec<[f32; 3]> = (0..9)
            .map(|i| [0.5 * (i % 5) as f32, (i / 5) as f32, 0.])
            .collect();
        line.push([0.5, 0., 0.]);
        let limit = Tree::new(&line, u64::MAX).ok().unwrap().visits + 1;
        assert!(Tree::new(&line, limit).is_ok());
        let tree = run_limited(&line, 0.5, 1, false, u64::MAX).unwrap();
        let cut = run_limited(&line, 0.5, 1, false, limit).unwrap();
        assert_eq!(cut, grid(&line, 0.5, 1).unwrap());
        assert_ne!(cut, tree);
    }

    #[test]
    fn a_far_point_changes_the_compiled_clusters() {
        // The compiled DBSCAN of Dbscan.cpp and Kdtree.cpp, built from the
        // C++ sources, gives these clusters: P = (0, 0, 0) and Q = (-1, 0, 0)
        // at epsilon 1 form one cluster alone, but a point A = (0, 5, 5),
        // 7.07 from both, sets the plane x = 0 that hides P from Q, and Q
        // drops out in either insertion order. A point outside every range
        // must not change a clustering, so the compiled rule is a defect,
        // not a convention, and the inclusive range is the default.
        let (a, p, q) = ([0., 5., 5.], [0., 0., 0.], [-1., 0., 0.]);
        assert_eq!(run_with(&[p, q], 1., 1, true).unwrap(), [vec![0, 1]]);
        assert_eq!(run_with(&[a, p, q], 1., 1, true).unwrap(), [vec![1]]);
        assert_eq!(run_with(&[a, q, p], 1., 1, true).unwrap(), [vec![2]]);
        assert_eq!(run(&[a, p, q], 1., 1).unwrap(), [vec![1, 2]]);
        assert_eq!(run(&[a, q, p], 1., 1).unwrap(), [vec![1, 2]]);
    }

    #[test]
    fn the_range_query_differs_only_at_the_plane_distance() {
        // On a grid of spacing epsilon every neighbour lies at exactly the
        // range, many behind a plane: the inclusive tree keeps all of them
        // and agrees with the grid, the compiled tree loses some.
        let lattice: Vec<[f32; 3]> = (0..64)
            .map(|i| [(i % 4) as f32, (i / 4 % 4) as f32, (i / 16) as f32])
            .collect();
        let inclusive = run(&lattice, 1., 6).unwrap();
        assert_eq!(sorted(inclusive.clone()), grid(&lattice, 1., 6).unwrap());
        assert_eq!(inclusive.iter().map(Vec::len).sum::<usize>(), 8);
        let compiled = run_with(&lattice, 1., 6, true).unwrap();
        assert!(compiled.iter().map(Vec::len).sum::<usize>() < 8);
        // Past the visit limit both modes take the inclusive grid: there
        // compiled_quirks does not give the C++ result.
        for compiled in [false, true] {
            let past = run_limited(&lattice, 1., 6, compiled, 10).unwrap();
            assert_eq!(past, grid(&lattice, 1., 6).unwrap());
        }
    }

    /// The members of each cluster in increasing order.
    fn sorted(mut clusters: Vec<Vec<u32>>) -> Vec<Vec<u32>> {
        clusters.iter_mut().for_each(|c| c.sort_unstable());
        clusters
    }

    #[test]
    fn the_grid_finds_the_clusters_of_the_tree() {
        // A pseudo-random cloud with dense and sparse parts, and duplicates.
        let mut state = 12345u32;
        let mut next = || {
            state = state.wrapping_mul(1_103_515_245).wrapping_add(12345);
            f32::from((state >> 16) as u16) / 65536.
        };
        let mut cloud: Vec<[f32; 3]> = (0..3000)
            .map(|i| {
                let s = if i % 3 == 0 { 2. } else { 20. };
                [s * next(), s * next(), 0.5 * next()]
            })
            .collect();
        cloud.extend_from_within(..40);
        for (eps, min) in [(0.3, 1), (0.3, 3), (1., 1), (1., 12), (0.05, 1), (5., 400)] {
            let tree = run(&cloud, eps, min).unwrap();
            assert!(!tree.is_empty());
            let grid = grid(&cloud, eps, min).unwrap();
            assert_eq!(grid, sorted(tree), "{eps} {min}");
            // Random coordinates never lie at exactly epsilon behind a plane.
            assert_eq!(run_with(&cloud, eps, min, true), run(&cloud, eps, min));
        }
        assert!(grid(&[[1e30, 0., 0.]], 1e-30, 1).is_none());
    }
}
