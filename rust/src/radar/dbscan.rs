//! DBSCAN of chrono_sensor/utils/Dbscan.cpp over the kd-tree of
//! chrono_sensor/utils/Kdtree.cpp, in f32 as compiled.
//!
//! The order of the members of a cluster follows the C++ exactly: the tree is
//! built in insertion order without balancing, a range query visits a node,
//! then its near side, then its far side, and returns its hits in reverse
//! visit order, because `rlist_insert` prepends them. Explicit stacks replace
//! the recursion of the C++, which a sorted input turns into a chain as deep
//! as the input is long.

/// Node visits that one call may spend in range queries. An unbalanced tree
/// makes a query linear in the point count, so a crafted input costs a
/// quadratic time. The calls with more visits return `None`.
pub const VISIT_LIMIT: u64 = 1 << 28;

const NONE: u32 = u32::MAX;

/// `struct kdtree` with one node per point. Node `i` holds point `i`.
struct Tree<'a> {
    points: &'a [[f32; 3]],
    dir: Vec<u8>,
    left: Vec<u32>,
    right: Vec<u32>,
    visits: u64,
}

impl<'a> Tree<'a> {
    /// `kd_create` and one `kd_insert` per point in order. A coordinate
    /// below the one of a node goes left, an equal or larger one right.
    fn new(points: &'a [[f32; 3]]) -> Option<Self> {
        let n = points.len();
        let mut tree = Tree {
            points,
            dir: Vec::new(),
            left: Vec::new(),
            right: Vec::new(),
            visits: 0,
        };
        for v in [&mut tree.left, &mut tree.right] {
            v.try_reserve_exact(n).ok()?;
            v.resize(n, NONE);
        }
        tree.dir.try_reserve_exact(n).ok()?;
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
                if tree.visits > VISIT_LIMIT {
                    return None;
                }
            }
        }
        Some(tree)
    }

    /// `kd_nearest_range` without ordering: the points within `range` of `pos`
    /// (squared distance at most `range * range` in f32) in the order of the
    /// result list, which is the reverse of the visit order.
    fn range(
        &mut self,
        pos: [f32; 3],
        range: f32,
        stack: &mut Vec<u32>,
        hits: &mut Vec<u32>,
    ) -> Option<()> {
        hits.clear();
        stack.clear();
        if self.points.is_empty() {
            return Some(());
        }
        stack.push(0);
        while let Some(node) = stack.pop() {
            self.visits += 1;
            if self.visits > VISIT_LIMIT {
                return None;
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
            if dx.abs() < range && far != NONE {
                stack.push(far);
            }
            if near != NONE {
                stack.push(near);
            }
        }
        hits.reverse();
        Some(())
    }
}

/// `DBSCAN::Run(points, epsilon, minimum)` followed by `getClusters()`. A
/// point is a core point with at least `minimum` other points within
/// `epsilon`, duplicates included. Only core points join a cluster: the
/// seed first, then the core points in the order of the breadth-first
/// search. Clusters are numbered by their seed in input order.
///
/// An empty input or a zero minimum gives no cluster, as the C++ that
/// returns FAILED. Returns `None` for a non-finite coordinate or epsilon,
/// when memory runs out or when the tree passes [VISIT_LIMIT].
pub fn run(points: &[[f32; 3]], epsilon: f32, minimum: u32) -> Option<Vec<Vec<u32>>> {
    let n = points.len();
    if !epsilon.is_finite() || points.iter().flatten().any(|c| !c.is_finite()) || n >= NONE as usize
    {
        return None;
    }
    if n == 0 || minimum < 1 {
        return Some(Vec::new());
    }
    let mut tree = Tree::new(points)?;
    let mut visited = Vec::new();
    visited.try_reserve_exact(n).ok()?;
    visited.resize(n, false);
    // `borderset` is cleared for every point of the main loop: a mark equal to
    // the current generation means membership.
    let mut border = Vec::new();
    border.try_reserve_exact(n).ok()?;
    border.resize(n, 0u32);
    let mut queue = std::collections::VecDeque::new();
    queue.try_reserve_exact(n).ok()?;
    let (mut stack, mut hits, mut more) = (Vec::new(), Vec::new(), Vec::new());
    for v in [&mut stack, &mut hits, &mut more] {
        v.try_reserve_exact(n).ok()?;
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
        tree.range(points[pid as usize], epsilon, &mut stack, &mut hits)?;
        if !enough(&hits, pid) {
            continue;
        }
        result.try_reserve(1).ok()?;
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
            tree.range(points[p as usize], epsilon, &mut stack, &mut more)?;
            if enough(&more, p) {
                members.try_reserve(1).ok()?;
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
            [vec![0, 9, 1, 2, 3, 4], vec![5, 6, 7], vec![8]]
        );
        // The ends 0 and 4 have one neighbor only.
        assert_eq!(run(&line, 0.5, 2).unwrap(), [vec![0, 9, 1, 2, 3], vec![6]]);
        assert!(run(&line, 0.5, 0).unwrap().is_empty());
        assert!(run(&[], 1., 1).unwrap().is_empty());
    }

    #[test]
    fn a_sorted_chain_hits_the_visit_limit_without_recursion() {
        let n = 1 << 15;
        let chain: Vec<[f32; 3]> = (0..n).map(|i| [i as f32, i as f32, i as f32]).collect();
        // Insertion alone walks n²/2 nodes, above the limit.
        assert!(run(&chain, 0.5, 1).is_none());
        let short = &chain[..1 << 12];
        assert!(run(short, 0.5, 1).unwrap().is_empty());
    }
}
