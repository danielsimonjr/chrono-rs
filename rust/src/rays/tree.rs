//! Bounding volume hierarchy over any set of boxes, for ray queries.
//!
//! A mesh stores its faces in one, and a scene stores its objects in another.
//! Median splits bound the depth by the logarithm of the item count, so the
//! traversal on a GPU needs a stack of fixed size.
use crate::{geometry::Aabb, math::Vec3};
use std::ops::Range;

/// Nodes are in depth-first order: the first child follows its parent.
#[derive(Clone, Debug)]
pub(crate) struct Node {
    pub(crate) bounds: Aabb,
    pub(crate) kind: Kind,
}

#[derive(Clone, Debug)]
pub(crate) enum Kind {
    /// Positions in [Tree::order].
    Items(Range<usize>),
    Children(usize, usize),
}

#[derive(Clone, Debug)]
pub(crate) struct Tree {
    pub(crate) nodes: Vec<Node>,
    pub(crate) order: Vec<usize>,
}

pub(crate) fn longest(v: Vec3) -> usize {
    if v.x >= v.y && v.x >= v.z {
        0
    } else if v.y >= v.z {
        1
    } else {
        2
    }
}

pub(crate) fn coord(v: Vec3, axis: usize) -> f64 {
    [v.x, v.y, v.z][axis]
}

impl Tree {
    /// Split until a leaf holds at most `leaf` items. No items give one leaf.
    /// Returns `None` if the memory is not available.
    pub(crate) fn new(boxes: &[Aabb], leaf: usize) -> Option<Self> {
        let count = boxes.len();
        let mut tree = Self {
            nodes: Vec::new(),
            order: Vec::new(),
        };
        tree.order.try_reserve_exact(count).ok()?;
        tree.order.extend(0..count);
        // Median splits need at most ceil(log2(count / leaf)) levels.
        let leaves = count.div_ceil(leaf).next_power_of_two();
        tree.nodes.try_reserve_exact(2 * leaves - 1).ok()?;
        tree.build(boxes, leaf, 0..count);
        Some(tree)
    }

    fn build(&mut self, boxes: &[Aabb], leaf: usize, items: Range<usize>) -> usize {
        let mut bounds = Aabb::default();
        let mut centers = Aabb::default();
        for &id in &self.order[items.clone()] {
            bounds = bounds.union(boxes[id]);
            centers.include(boxes[id].center());
        }
        let index = self.nodes.len();
        let (begin, end) = (items.start, items.end);
        self.nodes.push(Node {
            bounds,
            kind: Kind::Items(items),
        });
        if end - begin > leaf {
            let axis = longest(centers.size());
            let key = |i: usize| coord(boxes[i].center(), axis);
            let half = (end - begin) / 2;
            self.order[begin..end]
                .select_nth_unstable_by(half, |&i, &j| key(i).total_cmp(&key(j)).then(i.cmp(&j)));
            let a = self.build(boxes, leaf, begin..begin + half);
            let b = self.build(boxes, leaf, begin + half..end);
            self.nodes[index].kind = Kind::Children(a, b);
        }
        index
    }

    /// Move the boxes and keep the topology. The items must be the same ones.
    pub(crate) fn refit(&mut self, boxes: &[Aabb]) {
        for index in (0..self.nodes.len()).rev() {
            self.nodes[index].bounds = match &self.nodes[index].kind {
                Kind::Items(items) => (self.order[items.clone()].iter())
                    .fold(Aabb::default(), |sum, &id| sum.union(boxes[id])),
                &Kind::Children(a, b) => self.nodes[a].bounds.union(self.nodes[b].bounds),
            };
        }
    }

    /// Visit the leaves that `ray` enters before `far`, the nearer child first.
    /// `item` shortens `far` for a hit and returns true to stop the search.
    #[inline]
    pub(crate) fn visit(
        &self,
        ray: &Slabs,
        far: &mut f64,
        item: &mut impl FnMut(usize, &mut f64) -> bool,
    ) {
        if ray.entry(self.nodes[0].bounds, *far).is_some() {
            self.descend(0, ray, far, item);
        }
    }

    // The recursion has the depth of the tree and allocates no memory.
    fn descend(
        &self,
        index: usize,
        ray: &Slabs,
        far: &mut f64,
        item: &mut impl FnMut(usize, &mut f64) -> bool,
    ) -> bool {
        match &self.nodes[index].kind {
            Kind::Items(items) => self.order[items.clone()].iter().any(|&id| item(id, far)),
            &Kind::Children(a, b) => {
                let entry = |i: usize, far: f64| ray.entry(self.nodes[i].bounds, far);
                match (entry(a, *far), entry(b, *far)) {
                    (None, None) => false,
                    (Some(_), None) => self.descend(a, ray, far, item),
                    (None, Some(_)) => self.descend(b, ray, far, item),
                    (Some(x), Some(y)) => {
                        let (first, second, next) = if x <= y { (a, b, y) } else { (b, a, x) };
                        self.descend(first, ray, far, item)
                            || (next <= *far && self.descend(second, ray, far, item))
                    }
                }
            }
        }
    }
}

/// A ray prepared for box tests.
pub(crate) struct Slabs {
    origin: Vec3,
    direction: Vec3,
    reciprocal: Vec3,
    near: f64,
}

impl Slabs {
    pub(crate) fn new(origin: Vec3, direction: Vec3, near: f64) -> Self {
        let d = direction;
        Self {
            origin,
            direction,
            reciprocal: Vec3::new(d.x.recip(), d.y.recip(), d.z.recip()),
            near,
        }
    }

    // Closed slabs preserve zero-thickness triangles. Pad only the broad
    // phase to retain edge intersections after rounding the slab endpoints.
    #[inline]
    fn entry(&self, bounds: Aabb, far: f64) -> Option<f64> {
        let mut first = self.near;
        let mut last = far;
        let (a, b, o, d, r) = (
            bounds.min,
            bounds.max,
            self.origin,
            self.direction,
            self.reciprocal,
        );
        for (lo, hi, start, v, inv) in [
            (a.x, b.x, o.x, d.x, r.x),
            (a.y, b.y, o.y, d.y, r.y),
            (a.z, b.z, o.z, d.z, r.z),
        ] {
            if v == 0. {
                if start < lo || start > hi {
                    return None;
                }
                continue;
            }
            let (t0, t1) = if inv.is_finite() {
                ((lo - start) * inv, (hi - start) * inv)
            } else {
                ((lo - start) / v, (hi - start) / v)
            };
            first = first.max(t0.min(t1));
            last = last.min(t0.max(t1));
        }
        let entry = first * (1. - 8. * f64::EPSILON);
        (entry <= last).then_some(entry)
    }
}
