//! Memory of the sparse LU (`CsrMatrix::factor_lu_ordered`, the factor/solve split of Chrono's ChSolverSparseLU)
//! against its `max_entries` budget. A counting allocator measures the bytes that the factorization holds at its
//! peak, beyond the matrix itself.
//!
//! Bound, declared before the measurement: the stored factors take 16 bytes per entry (a row index and a value),
//! so a factorization limited to `max_entries` may hold `16 max_entries` bytes of factors plus a workspace of a few
//! words per unknown and the reordered copy of the matrix (16 bytes per nonzero). The bound below allows that, with
//! 128 bytes per unknown for the order, the elimination workspace (nine words per unknown), the permutations and
//! the pivots.
use chrono_rs::linear::{CsrMatrix, LinearError};
use std::{
    alloc::{GlobalAlloc, Layout, System},
    cell::Cell,
};

struct Counting;
thread_local! {
    static LIVE: Cell<usize> = const { Cell::new(0) };
    static PEAK: Cell<usize> = const { Cell::new(0) };
}
fn grow(bytes: usize) {
    let live = LIVE.with(|l| {
        l.set(l.get() + bytes);
        l.get()
    });
    PEAK.with(|p| p.set(p.get().max(live)));
}
fn shrink(bytes: usize) {
    LIVE.with(|l| l.set(l.get().saturating_sub(bytes)));
}
// SAFETY: every call forwards to the system allocator with the same arguments.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        grow(layout.size());
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        shrink(layout.size());
        unsafe { System.dealloc(ptr, layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        // The old and the new block coexist while the data moves.
        grow(new_size);
        let out = unsafe { System.realloc(ptr, layout, new_size) };
        shrink(layout.size());
        out
    }
}
#[global_allocator]
static COUNTING: Counting = Counting;

/// The pattern of a cube of `c³` hexahedra with 3 coordinates per node: every node couples to its 26 neighbours.
fn cube(c: usize) -> CsrMatrix {
    let m = c + 1;
    let id = |i: usize, j: usize, k: usize| (i * m + j) * m + k;
    let mut entries = Vec::new();
    for i in 0..m {
        for j in 0..m {
            for k in 0..m {
                let a = id(i, j, k);
                for di in [-1i64, 0, 1] {
                    for dj in [-1i64, 0, 1] {
                        for dk in [-1i64, 0, 1] {
                            let (p, q, r) = (i as i64 + di, j as i64 + dj, k as i64 + dk);
                            if [p, q, r].iter().any(|&v| v < 0 || v >= m as i64) {
                                continue;
                            }
                            let b = id(p as usize, q as usize, r as usize);
                            for x in 0..3 {
                                for y in 0..3 {
                                    let v = if a == b && x == y {
                                        60.
                                    } else if x == y {
                                        -1.
                                    } else {
                                        0.2
                                    };
                                    entries.push((3 * a + x, 3 * b + y, v));
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    CsrMatrix::from_triplets(3 * m * m * m, entries).unwrap()
}

/// Peak bytes held during `run` beyond those held before it.
fn peak<T>(run: impl FnOnce() -> T) -> (T, usize) {
    let before = LIVE.with(Cell::get);
    PEAK.with(|p| p.set(before));
    let out = run();
    (out, PEAK.with(Cell::get) - before)
}

fn bound(a: &CsrMatrix, n: usize, max_entries: usize) -> usize {
    16 * max_entries + 16 * a.stored_values() + 128 * n
}

#[test]
fn a_refused_factorization_stays_within_its_budget() {
    let a = cube(11);
    let n = 3 * 12 * 12 * 12;
    let max_entries = 2_000_000;
    let (result, bytes) = peak(|| a.factor_lu_ordered(max_entries));
    assert_eq!(result.unwrap_err(), LinearError::StorageLimit);
    eprintln!(
        "refused cube: {bytes} bytes, bound {}",
        bound(&a, n, max_entries)
    );
    assert!(
        bytes <= bound(&a, n, max_entries),
        "{bytes} > {}",
        bound(&a, n, max_entries)
    );
}

#[test]
fn an_accepted_factorization_stays_within_its_budget() {
    let a = cube(8);
    let n = 3 * 9 * 9 * 9;
    let stored = a.factor_lu_ordered(usize::MAX).unwrap().stored_entries();
    // The exact budget and one entry below it.
    let (result, bytes) = peak(|| a.factor_lu_ordered(stored));
    assert_eq!(result.unwrap().stored_entries(), stored);
    assert!(
        bytes <= bound(&a, n, stored),
        "{bytes} > {}",
        bound(&a, n, stored)
    );
    let (result, bytes) = peak(|| a.factor_lu_ordered(stored - 1));
    assert_eq!(result.unwrap_err(), LinearError::StorageLimit);
    assert!(
        bytes <= bound(&a, n, stored),
        "{bytes} > {}",
        bound(&a, n, stored)
    );
}
