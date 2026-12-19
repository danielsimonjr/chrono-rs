//! Core-only clustering following chrono_sensor/utils/Dbscan.cpp.
//! A median-split tree counts whole neighborhoods without storing edges.
use crate::{geometry::Aabb, math::Vec3};

const UNASSIGNED: usize = usize::MAX;
const LEAF: usize = 16;

/// Count other samples, including duplicates. Only core samples can belong
/// to a component. Number components by their first original sample.
pub(super) fn labels(points: &[Vec3], epsilon: f64, min_neighbors: usize) -> Option<Vec<usize>> {
    if !epsilon.is_finite()
        || epsilon <= 0.
        || min_neighbors == 0
        || !points.iter().all(|p| p.is_finite())
    {
        return None;
    }
    let n = points.len();
    let mut result = Vec::new();
    result.try_reserve_exact(n).ok()?;
    if min_neighbors >= n {
        result.resize(n, 0);
        return Some(result);
    }
    let mut tree = Tree {
        points,
        epsilon,
        order: Vec::new(),
        nodes: Vec::new(),
    };
    tree.order.try_reserve_exact(n).ok()?;
    tree.order.extend(0..n);
    tree.build(0, n)?;
    // A closed ball includes its center. Raising the threshold by one
    // excludes exactly that sample, even when many locations coincide.
    let threshold = min_neighbors + 1;
    for &p in points {
        let core = tree.count(0, p, threshold) >= threshold;
        result.push(if core { UNASSIGNED } else { 0 });
    }
    let mut queue = Vec::new();
    queue.try_reserve_exact(n).ok()?;
    let mut component = 0;
    for i in 0..n {
        if result[i] != UNASSIGNED {
            continue;
        }
        component += 1;
        result[i] = component;
        queue.clear();
        queue.push(i);
        let mut head = 0;
        while head < queue.len() {
            tree.expand(0, points[queue[head]], component, &mut result, &mut queue);
            head += 1;
        }
    }
    Some(result)
}

struct Tree<'a> {
    points: &'a [Vec3],
    epsilon: f64,
    order: Vec<usize>,
    nodes: Vec<Node>,
}

#[derive(Clone, Copy)]
struct Node {
    bounds: Aabb,
    start: usize,
    end: usize,
    // Preorder storage: the left child follows the parent. Zero marks a leaf.
    right: usize,
    exhausted: bool,
}

impl Node {
    fn outside(self, p: Vec3, epsilon: f64) -> bool {
        let Aabb { min, max } = self.bounds;
        let closest = Vec3::new(
            p.x.clamp(min.x, max.x),
            p.y.clamp(min.y, max.y),
            p.z.clamp(min.z, max.z),
        );
        (closest - p).norm() > epsilon
    }

    fn inside(self, p: Vec3, epsilon: f64) -> bool {
        let a = self.bounds.min - p;
        let b = self.bounds.max - p;
        Vec3::new(
            a.x.abs().max(b.x.abs()),
            a.y.abs().max(b.y.abs()),
            a.z.abs().max(b.z.abs()),
        )
        .norm()
            <= epsilon
    }
}

impl Tree<'_> {
    fn build(&mut self, start: usize, end: usize) -> Option<usize> {
        let mut bounds = Aabb::default();
        for &i in &self.order[start..end] {
            bounds.include(self.points[i]);
        }
        let id = self.nodes.len();
        self.nodes.try_reserve(1).ok()?;
        self.nodes.push(Node {
            bounds,
            start,
            end,
            right: 0,
            exhausted: false,
        });
        if end - start > LEAF && bounds.min != bounds.max {
            let span = bounds.size();
            let value = |i: usize| {
                let p = self.points[i];
                if span.x >= span.y && span.x >= span.z {
                    p.x
                } else if span.y >= span.z {
                    p.y
                } else {
                    p.z
                }
            };
            let half = (end - start) / 2;
            self.order[start..end]
                .select_nth_unstable_by(half, |&i, &j| value(i).total_cmp(&value(j)));
            let mid = start + half;
            self.build(start, mid)?;
            self.nodes[id].right = self.build(mid, end)?;
        }
        Some(id)
    }

    fn count(&self, id: usize, p: Vec3, needed: usize) -> usize {
        let node = self.nodes[id];
        if node.outside(p, self.epsilon) {
            return 0;
        }
        if node.inside(p, self.epsilon) {
            return node.end - node.start;
        }
        if node.right == 0 {
            return self.order[node.start..node.end]
                .iter()
                .filter(|&&i| (self.points[i] - p).norm() <= self.epsilon)
                .take(needed)
                .count();
        }
        let left = self.count(id + 1, p, needed);
        if left >= needed {
            left
        } else {
            left + self.count(node.right, p, needed - left)
        }
    }

    // Retire a subtree permanently once all its core points are queued.
    // Every coincident leaf is consumed by a single expansion.
    fn expand(
        &mut self,
        id: usize,
        p: Vec3,
        component: usize,
        result: &mut [usize],
        queue: &mut Vec<usize>,
    ) {
        let node = self.nodes[id];
        if node.exhausted || node.outside(p, self.epsilon) {
            return;
        }
        let full = node.inside(p, self.epsilon);
        if node.right != 0 && !full {
            self.expand(id + 1, p, component, result, queue);
            self.expand(node.right, p, component, result, queue);
            self.nodes[id].exhausted =
                self.nodes[id + 1].exhausted && self.nodes[node.right].exhausted;
            return;
        }
        let mut exhausted = true;
        for &i in &self.order[node.start..node.end] {
            if result[i] == UNASSIGNED {
                if full || (self.points[i] - p).norm() <= self.epsilon {
                    result[i] = component;
                    queue.push(i);
                } else {
                    exhausted = false;
                }
            }
        }
        self.nodes[id].exhausted = exhausted;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn noncore_border_does_not_join_or_connect_components() {
        // The sample at x=1 touches both groups but has only two neighbors.
        let points = [1., 3., -1., 0., 3., 3., -1., 2., -1.].map(|x| Vec3::X * x);
        assert_eq!(labels(&points, 1., 3).unwrap(), [0, 1, 2, 2, 1, 1, 2, 1, 2]);
        assert_eq!(labels(&points, 1., 2).unwrap(), [1; 9]);
    }

    #[test]
    fn threshold_excludes_self_and_includes_the_exact_radius() {
        let points = [Vec3::ZERO, Vec3::new(3., 4., 0.)];
        assert_eq!(labels(&points, 5., 1).unwrap(), [1, 1]);
        assert_eq!(labels(&points, 5., 2).unwrap(), [0, 0]);
        assert_eq!(labels(&points, 5.0_f64.next_down(), 1).unwrap(), [0, 0]);
        assert_eq!(labels(&[Vec3::ZERO], 1., 1).unwrap(), [0]);
        assert_eq!(
            labels(&[Vec3::ZERO, Vec3::X * 1e200], 1e199, 1).unwrap(),
            [0, 0]
        );
        assert_eq!(
            labels(&[Vec3::ZERO, Vec3::X * 1e-200], 1e-201, 1).unwrap(),
            [0, 0]
        );
    }

    #[test]
    fn coincident_returns_are_distinct_neighbors() {
        let points = vec![Vec3::Z; 10_000];
        assert_eq!(labels(&points, 0.01, 9999).unwrap(), vec![1; 10_000]);
        assert_eq!(labels(&points, 0.01, 10_000).unwrap(), vec![0; 10_000]);
    }

    #[test]
    fn transitive_core_chain_spans_multiple_subtrees() {
        let points: Vec<_> = (0..513).rev().map(|i| Vec3::Z * i as f64).collect();
        let mut expected = vec![1; 513];
        expected[0] = 0;
        expected[512] = 0;
        assert_eq!(labels(&points, 1., 2).unwrap(), expected);
    }

    fn brute(points: &[Vec3], epsilon: f64, min_neighbors: usize) -> Vec<usize> {
        let close = |i: usize, j: usize| i != j && (points[i] - points[j]).norm() <= epsilon;
        let core: Vec<_> = (0..points.len())
            .map(|i| (0..points.len()).filter(|&j| close(i, j)).count() >= min_neighbors)
            .collect();
        let mut labels = vec![0; points.len()];
        let mut component = 0;
        for i in 0..points.len() {
            if !core[i] || labels[i] != 0 {
                continue;
            }
            component += 1;
            let mut stack = vec![i];
            labels[i] = component;
            while let Some(k) = stack.pop() {
                for j in 0..points.len() {
                    if core[j] && labels[j] == 0 && close(k, j) {
                        labels[j] = component;
                        stack.push(j);
                    }
                }
            }
        }
        labels
    }

    #[test]
    fn mixed_density_cloud_matches_brute_force() {
        let points: Vec<_> = (0..257)
            .map(|i| {
                Vec3::new(
                    (i * 43 % 13) as f64,
                    (i * i % 17) as f64,
                    (i * 23 % 7) as f64,
                )
            })
            .collect();
        for (eps, min) in [(1., 1), (2., 3), (3., 11), (4., 16), (32., 256)] {
            assert_eq!(labels(&points, eps, min).unwrap(), brute(&points, eps, min));
        }
    }

    #[test]
    fn empty_and_invalid_inputs() {
        assert_eq!(labels(&[], 1., 1), Some(vec![]));
        assert_eq!(labels(&[Vec3::Y], 1., usize::MAX), Some(vec![0]));
        for epsilon in [0., -1., f64::INFINITY, f64::NAN] {
            assert!(labels(&[], epsilon, 1).is_none());
        }
        assert!(labels(&[], 1., 0).is_none());
        assert!(labels(&[Vec3::new(0., 0., f64::INFINITY)], 1., 1).is_none());
    }
}
