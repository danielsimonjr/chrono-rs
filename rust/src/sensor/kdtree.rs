//! The k-d tree of Kdtree.h (chrono_sensor/utils, after kdtree by John
//! Tsiombikas): three-dimensional points in single precision, each with a
//! `u32` in place of the `void*` data of the C++. The radar DBSCAN of
//! rust/src/radar/dbscan.rs runs its range queries on this tree.
//!
//! Insertion splits on x, y and z in turn: a coordinate below the one of a
//! node goes left, an equal or larger one right. A range query returns the
//! points whose squared distance is at most `range * range` in f32, in the
//! order of the C++ result list, which is the reverse of the visit order.
//! Kdtree.cpp:156 searches the far side of a plane only while
//! `|dx| < range`, so a point at exactly `range` behind a plane is lost;
//! the default here searches while `|dx| <= range`, and
//! [KdTree::nearest_range_with] with `compiled_quirks` gives the C++ test.

/// Most points of one tree through [KdTree::insert]: 25 bytes each, so a
/// full tree takes 25 MiB.
pub const MAX_KD_NODES: usize = 1 << 20;

const NONE: u32 = u32::MAX;

/// A visit budget of the queries of the radar DBSCAN.
pub(crate) struct Budget {
    pub(crate) visits: u64,
    pub(crate) limit: u64,
}

impl Budget {
    /// Count one visit; false once the limit is passed.
    fn step(&mut self) -> bool {
        self.visits += 1;
        self.visits <= self.limit
    }
}

/// `struct kdtree`: the nodes in insertion order, node `i` holding point `i`,
/// and `struct kdhyperrect`, the bounding box of the points.
#[derive(Clone, Debug, Default)]
pub struct KdTree {
    pos: Vec<[f32; 3]>,
    data: Vec<u32>,
    dir: Vec<u8>,
    left: Vec<u32>,
    right: Vec<u32>,
    rect: Option<[[f32; 3]; 2]>,
}

/// `struct kdres`: the result list of a query with its cursor
/// (`kd_res_rewind`, `kd_res_end`, `kd_res_next` as [KdResults::advance], `kd_res_item`).
#[derive(Clone, Debug, PartialEq)]
pub struct KdResults {
    items: Vec<([f32; 3], u32)>,
    cursor: usize,
}

impl KdResults {
    /// `kd_res_size`: the number of results.
    pub fn size(&self) -> usize {
        self.items.len()
    }

    /// The results in list order: position and data.
    pub fn items(&self) -> &[([f32; 3], u32)] {
        &self.items
    }

    /// `kd_res_rewind`: back to the first result.
    pub fn rewind(&mut self) {
        self.cursor = 0;
    }

    /// `kd_res_end`: whether the cursor is past the last result.
    pub fn end(&self) -> bool {
        self.cursor >= self.items.len()
    }

    /// `kd_res_next`: move to the next result; whether there is one. At the
    /// end the cursor stays there, where the C++ reads a null node.
    pub fn advance(&mut self) -> bool {
        if self.end() {
            return false;
        }
        self.cursor += 1;
        !self.end()
    }

    /// `kd_res_item`: the position and data at the cursor; None at the end.
    pub fn item(&self) -> Option<([f32; 3], u32)> {
        self.items.get(self.cursor).copied()
    }
}

/// The squared distance of `find_nearest`, summed in f32 over x, y and z.
fn dist_sq(a: [f32; 3], b: [f32; 3]) -> f32 {
    let mut d = 0f32;
    for i in 0..3 {
        d += (a[i] - b[i]) * (a[i] - b[i]);
    }
    d
}

impl KdTree {
    /// `kd_create`: an empty tree.
    pub fn new() -> Self {
        Self::default()
    }

    /// An empty tree with room for `n` points; None when memory runs out.
    pub(crate) fn try_with_capacity(n: usize) -> Option<Self> {
        let mut tree = Self::new();
        tree.pos.try_reserve_exact(n).ok()?;
        tree.data.try_reserve_exact(n).ok()?;
        tree.dir.try_reserve_exact(n).ok()?;
        tree.left.try_reserve_exact(n).ok()?;
        tree.right.try_reserve_exact(n).ok()?;
        Some(tree)
    }

    /// The number of points.
    pub fn len(&self) -> usize {
        self.pos.len()
    }

    /// Whether the tree has no point.
    pub fn is_empty(&self) -> bool {
        self.pos.is_empty()
    }

    /// The bounding box of the points (`struct kdhyperrect`): minimum and
    /// maximum corner; None for an empty tree.
    pub fn bounds(&self) -> Option<[[f32; 3]; 2]> {
        self.rect
    }

    /// `kd_clear`: remove every point.
    pub fn clear(&mut self) {
        for v in [&mut self.left, &mut self.right, &mut self.data] {
            v.clear();
        }
        self.pos.clear();
        self.dir.clear();
        self.rect = None;
    }

    /// `kd_insert`: add a point with its data. False, with the tree kept, for
    /// a coordinate that is not finite, past [MAX_KD_NODES] points or when
    /// memory runs out.
    pub fn insert(&mut self, pos: [f32; 3], data: u32) -> bool {
        if !pos.iter().all(|c| c.is_finite()) || self.len() >= MAX_KD_NODES {
            return false;
        }
        let room = self.pos.try_reserve(1).is_ok()
            && self.data.try_reserve(1).is_ok()
            && self.dir.try_reserve(1).is_ok()
            && self.left.try_reserve(1).is_ok()
            && self.right.try_reserve(1).is_ok();
        let mut budget = Budget {
            visits: 0,
            limit: u64::MAX,
        };
        room && self.insert_counted(pos, data, &mut budget).is_some()
    }

    /// [KdTree::insert] without the checks, counting one visit per step
    /// down the tree. None, with the tree kept, once the budget is passed.
    /// The caller has reserved the room.
    pub(crate) fn insert_counted(
        &mut self,
        pos: [f32; 3],
        data: u32,
        budget: &mut Budget,
    ) -> Option<()> {
        let i = self.pos.len() as u32;
        let mut dir = 0u8;
        if !self.pos.is_empty() {
            let mut node = 0usize;
            loop {
                let d = usize::from(self.dir[node]);
                let child = if pos[d] < self.pos[node][d] {
                    self.left[node]
                } else {
                    self.right[node]
                };
                if child == NONE {
                    if pos[d] < self.pos[node][d] {
                        self.left[node] = i;
                    } else {
                        self.right[node] = i;
                    }
                    dir = ((d + 1) % 3) as u8;
                    break;
                }
                node = child as usize;
                if !budget.step() {
                    return None;
                }
            }
        }
        self.pos.push(pos);
        self.data.push(data);
        self.dir.push(dir);
        self.left.push(NONE);
        self.right.push(NONE);
        let rect = self.rect.get_or_insert([pos, pos]);
        for k in 0..3 {
            if pos[k] < rect[0][k] {
                rect[0][k] = pos[k];
            }
            if pos[k] > rect[1][k] {
                rect[1][k] = pos[k];
            }
        }
        Some(())
    }

    /// `kd_nearest_range` with the inclusive plane test (see the module).
    /// None for a coordinate or range that is not finite.
    pub fn nearest_range(&self, pos: [f32; 3], range: f32) -> Option<KdResults> {
        self.nearest_range_with(pos, range, false)
    }

    /// [KdTree::nearest_range], or the strict plane test of Kdtree.cpp:156
    /// with `compiled_quirks`.
    pub fn nearest_range_with(
        &self,
        pos: [f32; 3],
        range: f32,
        compiled_quirks: bool,
    ) -> Option<KdResults> {
        if !pos.iter().all(|c| c.is_finite()) || !range.is_finite() {
            return None;
        }
        let (mut stack, mut hits) = (Vec::new(), Vec::new());
        let mut budget = Budget {
            visits: 0,
            limit: u64::MAX,
        };
        self.range_into(
            pos,
            range,
            compiled_quirks,
            &mut stack,
            &mut hits,
            &mut budget,
        )?;
        let items = hits
            .iter()
            .map(|&n| (self.pos[n as usize], self.data[n as usize]))
            .collect();
        Some(KdResults { items, cursor: 0 })
    }

    /// The nodes of `find_nearest` in list order into `hits`, with one visit
    /// counted per node. None once the budget is passed.
    pub(crate) fn range_into(
        &self,
        pos: [f32; 3],
        range: f32,
        compiled: bool,
        stack: &mut Vec<u32>,
        hits: &mut Vec<u32>,
        budget: &mut Budget,
    ) -> Option<()> {
        hits.clear();
        stack.clear();
        if self.pos.is_empty() {
            return Some(());
        }
        stack.push(0);
        while let Some(node) = stack.pop() {
            if !budget.step() {
                return None;
            }
            let n = node as usize;
            let q = self.pos[n];
            if dist_sq(q, pos) <= range * range {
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
        Some(())
    }

    /// `kd_nearest`: the point nearest to `pos`, found as `kd_nearest_i` does
    /// with the bounding box; on a tie the first found in the order nearer
    /// side, node, farther side. None for an empty tree or a coordinate that
    /// is not finite.
    pub fn nearest(&self, pos: [f32; 3]) -> Option<KdResults> {
        let mut rect = self.rect?;
        if !pos.iter().all(|c| c.is_finite()) {
            return None;
        }
        let mut result = 0usize;
        let mut best = dist_sq(self.pos[0], pos);
        // Frames of the recursion: node, phase (0 before the nearer side,
        // 1 after it, 2 after the farther side) and the saved box coordinate.
        let mut stack: Vec<(usize, u8, f32)> = vec![(0, 0, 0.)];
        while let Some(&(n, phase, saved)) = stack.last() {
            let top = stack.len() - 1;
            let d = usize::from(self.dir[n]);
            let split = self.pos[n][d];
            // The nearer side shrinks the maximum (left) or the minimum (right).
            let (nearer, farther, near_corner) = if pos[d] - split <= 0. {
                (self.left[n], self.right[n], 1)
            } else {
                (self.right[n], self.left[n], 0)
            };
            let far_corner = 1 - near_corner;
            match phase {
                0 => {
                    stack[top].1 = 1;
                    if nearer != NONE {
                        stack[top].2 = rect[near_corner][d];
                        rect[near_corner][d] = split;
                        stack.push((nearer as usize, 0, 0.));
                    }
                }
                1 => {
                    if nearer != NONE {
                        rect[near_corner][d] = saved;
                    }
                    let dist = dist_sq(self.pos[n], pos);
                    if dist < best {
                        result = n;
                        best = dist;
                    }
                    if farther != NONE {
                        let keep = rect[far_corner][d];
                        rect[far_corner][d] = split;
                        if box_dist_sq(&rect, pos) < best {
                            stack[top] = (n, 2, keep);
                            stack.push((farther as usize, 0, 0.));
                            continue;
                        }
                        rect[far_corner][d] = keep;
                    }
                    stack.pop();
                }
                _ => {
                    rect[far_corner][d] = saved;
                    stack.pop();
                }
            }
        }
        Some(KdResults {
            items: vec![(self.pos[result], self.data[result])],
            cursor: 0,
        })
    }
}

/// `hyperrect_dist_sq`: the squared distance from `pos` to the box, in f32.
fn box_dist_sq(rect: &[[f32; 3]; 2], pos: [f32; 3]) -> f32 {
    let mut result = 0f32;
    for i in 0..3 {
        if pos[i] < rect[0][i] {
            result += (rect[0][i] - pos[i]) * (rect[0][i] - pos[i]);
        } else if pos[i] > rect[1][i] {
            result += (rect[1][i] - pos[i]) * (rect[1][i] - pos[i]);
        }
    }
    result
}
