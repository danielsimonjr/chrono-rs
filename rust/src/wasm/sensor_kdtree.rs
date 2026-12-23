//! Wasm exports of the k-d tree of Kdtree.h ([KdTree]).

use super::geometry::DATA;
use crate::sensor::kdtree::{KdResults, KdTree};
use std::cell::RefCell;

/// Most trees alive at once.
pub const MAX_TREES: usize = 16;
/// Most points of all trees together: 25 bytes each, and a range result of
/// every point takes 32 bytes in DATA and 16 in the result list, so one
/// call stays below 96 MiB of Wasm memory.
pub const MAX_WASM_KD_NODES: usize = 1 << 19;

thread_local! {
    static TREES: RefCell<Vec<Option<KdTree>>> = const { RefCell::new(Vec::new()) };
}

fn with_tree<T>(h: i32, f: impl FnOnce(&mut KdTree) -> T) -> Option<T> {
    TREES.with_borrow_mut(|t| t.get_mut(usize::try_from(h).ok()?)?.as_mut().map(f))
}

fn publish(set: Option<KdResults>) -> i32 {
    let Some(set) = set else { return -1 };
    let mut v = Vec::new();
    if v.try_reserve_exact(4 * set.size()).is_err() {
        return -1;
    }
    for &(p, d) in set.items() {
        v.extend([
            f64::from(p[0]),
            f64::from(p[1]),
            f64::from(p[2]),
            f64::from(d),
        ]);
    }
    DATA.with_borrow_mut(|d| *d = v);
    set.size() as i32
}

/// `kd_create`: the handle of a new tree, or -1 past [MAX_TREES].
#[no_mangle]
pub extern "C" fn kdtree_new() -> i32 {
    TREES.with_borrow_mut(|t| {
        if let Some(i) = t.iter().position(Option::is_none) {
            t[i] = Some(KdTree::new());
            return i as i32;
        }
        if t.len() >= MAX_TREES {
            return -1;
        }
        t.push(Some(KdTree::new()));
        t.len() as i32 - 1
    })
}

/// `kd_free`: whether the handle named a tree.
#[no_mangle]
pub extern "C" fn kdtree_free(h: i32) -> bool {
    TREES.with_borrow_mut(|t| {
        usize::try_from(h)
            .ok()
            .and_then(|i| t.get_mut(i))
            .and_then(Option::take)
            .is_some()
    })
}

/// `kd_insert`. False, with the tree kept, for a bad handle or coordinate,
/// or past [MAX_WASM_KD_NODES] points in all trees.
#[no_mangle]
pub extern "C" fn kdtree_insert(h: i32, x: f32, y: f32, z: f32, data: u32) -> bool {
    let total: usize = TREES.with_borrow(|t| t.iter().flatten().map(KdTree::len).sum());
    total < MAX_WASM_KD_NODES && with_tree(h, |t| t.insert([x, y, z], data)).unwrap_or(false)
}

/// `kd_clear`: whether the handle named a tree.
#[no_mangle]
pub extern "C" fn kdtree_clear(h: i32) -> bool {
    with_tree(h, KdTree::clear).is_some()
}

/// The number of points of a tree, or -1 for a bad handle.
#[no_mangle]
pub extern "C" fn kdtree_len(h: i32) -> i32 {
    with_tree(h, |t| t.len() as i32).unwrap_or(-1)
}

/// The bounding box in DATA (minimum, then maximum corner): 6, or 0 for an
/// empty tree, -1 for a bad handle.
#[no_mangle]
pub extern "C" fn kdtree_bounds(h: i32) -> i32 {
    match with_tree(h, |t| t.bounds()) {
        None => -1,
        Some(None) => 0,
        Some(Some(b)) => {
            DATA.with_borrow_mut(|d| *d = b.iter().flatten().map(|&v| f64::from(v)).collect());
            6
        }
    }
}

/// `kd_nearest_range` (`compiled` for the strict plane test of the C++):
/// the results in list order in DATA, four values each (position and
/// data). Returns their number, or -1 for a bad handle or argument.
#[no_mangle]
pub extern "C" fn kdtree_range(h: i32, x: f32, y: f32, z: f32, range: f32, compiled: bool) -> i32 {
    publish(with_tree(h, |t| t.nearest_range_with([x, y, z], range, compiled)).flatten())
}

/// `kd_nearest`: the point in DATA as for [kdtree_range]; 1, 0 for an empty
/// tree, -1 for a bad handle or coordinate.
#[no_mangle]
pub extern "C" fn kdtree_nearest(h: i32, x: f32, y: f32, z: f32) -> i32 {
    match with_tree(h, |t| (t.is_empty(), t.nearest([x, y, z]))) {
        Some((true, _)) => 0,
        Some((false, set)) => publish(set),
        None => -1,
    }
}
