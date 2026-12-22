//! Replays sph-grid.csv, the host build of the neighbor search of SphCollisionSystem.cu
//! (src/tests/rust/sph-grid.sh, 64-bit Real): fillActiveListD, calcHashD, the stable sort by
//! cell, findCellStartEndD, OriginalToSortedD, neighborSearchNum and neighborSearchID on a closed
//! box (with walls and solids below and beside the domain, a boundary marker three cells outside
//! the x axis and inactive markers) and on a domain with a periodic x axis.
//!
//! Tolerance, declared before the comparison: every value is an integer (cell hash, index,
//! offset or list entry) and must be equal. The replay uses `compiled_quirks`, which the
//! outside marker needs; the documented lists are checked against it.
use chrono_rs::{
    math::Vec3,
    sph::grid::{neighbor_search, Grid, Neighbors, SearchError, SearchParams},
};

use std::{
    alloc::{GlobalAlloc, Layout, System},
    cell::Cell,
};

// Counts the bytes that each test thread holds, to bound the memory of one search.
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

// Only the CSV helpers: every value of this replay is an integer.
#[allow(dead_code)]
#[path = "common/sph_replay.rs"]
mod replay;
use replay::{rows, vec3};

struct Case {
    origin: Vec3,
    params: SearchParams,
    position: Vec<Vec3>,
    fluid: Vec<bool>,
    active: Vec<u32>,
    expected: Neighbors,
}

fn cases() -> Vec<Case> {
    let mut cases: Vec<Case> = Vec::new();
    for r in rows(include_str!("sph-grid.csv")) {
        let int = |x: f64| x as u32;
        match r[0] as u32 {
            70 => {
                let size = [r[8] as i32, r[9] as i32, r[10] as i32];
                let periodic = [r[11] != 0.0, r[12] != 0.0, r[13] != 0.0];
                let grid = Grid::new(vec3(&r[2..5]), vec3(&r[5..8]), size, periodic).unwrap();
                let cells = (size[0] * size[1] * size[2]) as usize;
                cases.push(Case {
                    origin: vec3(&r[2..5]),
                    params: SearchParams {
                        grid,
                        h: r[14],
                        h_multiplier: r[15],
                        eps_min_dis: r[16],
                        box_dims: vec3(&r[17..20]),
                        compiled_quirks: true,
                    },
                    position: Vec::new(),
                    fluid: Vec::new(),
                    active: Vec::new(),
                    expected: Neighbors {
                        order: Vec::new(),
                        hashes: Vec::new(),
                        cell_start: vec![0; cells],
                        cell_end: vec![0; cells],
                        start: Vec::new(),
                        list: Vec::new(),
                    },
                });
            }
            71 => {
                let c = cases.last_mut().unwrap();
                c.position.push(vec3(&r[3..6]));
                c.fluid.push(r[6] < -0.5);
                if r[7] == 1.0 {
                    c.active.push(int(r[2]));
                }
            }
            72 => {
                let e = &mut cases.last_mut().unwrap().expected;
                e.hashes.push(int(r[3]));
                e.order.push(int(r[4]));
            }
            73 => {
                let e = &mut cases.last_mut().unwrap().expected;
                e.cell_start[r[2] as usize] = int(r[3]);
                e.cell_end[r[2] as usize] = int(r[4]);
            }
            74 => {
                let e = &mut cases.last_mut().unwrap().expected;
                e.start.push(int(r[3]));
                e.list.extend(r[4..].iter().map(|&x| int(x)));
            }
            tag => panic!("unknown row {tag}"),
        }
    }
    cases
}

#[test]
fn neighbor_search_matches_the_upstream_kernels() {
    let cases = cases();
    assert_eq!(cases.len(), 2);
    let mut pairs = 0;
    for (id, c) in cases.iter().enumerate() {
        let got = neighbor_search(&c.params, &c.position, &c.fluid, &c.active).unwrap();
        let e = &c.expected;
        assert_eq!(got.hashes, e.hashes, "case {id}: hashes");
        assert_eq!(got.order, e.order, "case {id}: sorted order");
        assert_eq!(got.cell_start, e.cell_start, "case {id}: cell start");
        assert_eq!(got.cell_end, e.cell_end, "case {id}: cell end");
        assert_eq!(got.start, e.start, "case {id}: offsets");
        assert_eq!(got.list, e.list, "case {id}: lists");
        pairs += got.list.len();
    }
    assert!(pairs > 10_000);
}

/// The documented lists differ from the compiled ones only for the marker outside the grid: it
/// keeps itself and its last neighbor.
#[test]
fn documented_lists_keep_every_marker() {
    let c = &cases()[0];
    let quirks = neighbor_search(&c.params, &c.position, &c.fluid, &c.active).unwrap();
    let p = SearchParams {
        compiled_quirks: false,
        ..c.params
    };
    let fixed = neighbor_search(&p, &c.position, &c.fluid, &c.active).unwrap();
    let outside = (c.position.len() - 1) as u32;
    let k = fixed.order.iter().position(|&i| i == outside).unwrap();
    let list =
        |n: &Neighbors, k: usize| n.list[n.start[k] as usize..n.start[k + 1] as usize].to_vec();
    assert_eq!(list(&fixed, k)[0], k as u32);
    assert_eq!(list(&fixed, k).len(), list(&quirks, k).len() + 1);
    for m in (0..fixed.order.len()).filter(|&m| m != k) {
        assert_eq!(list(&fixed, m), list(&quirks, m));
        assert_eq!(list(&fixed, m)[0], m as u32);
    }
}

#[test]
fn rejected_searches() {
    let c = &cases()[0];
    let mut far = c.position.clone();
    let fluid = c.active.iter().position(|&i| c.fluid[i as usize]).unwrap();
    let index = c.active[fluid];
    far[index as usize].x = -1.0;
    assert_eq!(
        neighbor_search(&c.params, &far, &c.fluid, &c.active),
        Err(SearchError::OutOfDomain(index))
    );
    far[index as usize].x = f64::NAN;
    assert_eq!(
        neighbor_search(&c.params, &far, &c.fluid, &c.active),
        Err(SearchError::NonFinite(index))
    );
    let bad = [c.position.len() as u32];
    assert_eq!(
        neighbor_search(&c.params, &c.position, &c.fluid, &bad),
        Err(SearchError::InvalidInput)
    );
    assert_eq!(
        neighbor_search(&c.params, &c.position, &c.fluid[1..], &c.active),
        Err(SearchError::InvalidInput)
    );
    // A support radius longer than a cell would miss neighbors.
    let mut wide = c.params;
    wide.h *= 1.5;
    assert_eq!(
        neighbor_search(&wide, &c.position, &c.fluid, &c.active),
        Err(SearchError::InvalidInput)
    );
    // A periodic axis needs three cells; one cell still works without wrapping.
    let point = [Vec3::splat(0.5)];
    let grid = |n, periodic| SearchParams {
        grid: Grid::new(Vec3::ZERO, Vec3::splat(1.0), [n, n, n], [periodic; 3]).unwrap(),
        h: 0.5,
        h_multiplier: 2.0,
        eps_min_dis: 1e-8,
        box_dims: Vec3::splat(n as f64),
        compiled_quirks: false,
    };
    let search = |n, periodic| neighbor_search(&grid(n, periodic), &point, &[true], &[0]);
    assert_eq!(search(2, true), Err(SearchError::InvalidInput));
    assert!(search(3, true).is_ok() && search(1, false).is_ok());
}

/// The distance tests have a budget: markers piled into one cell test every pair.
#[test]
fn piled_markers_exhaust_the_test_budget() {
    let p = SearchParams {
        grid: Grid::new(Vec3::ZERO, Vec3::splat(1.0), [1, 1, 1], [false; 3]).unwrap(),
        h: 1e-9,
        h_multiplier: 2.0,
        eps_min_dis: 1e-8,
        box_dims: Vec3::splat(1.0),
        compiled_quirks: false,
    };
    let n = (chrono_rs::sph::grid::MAX_SEARCH_TESTS as f64).sqrt() as usize + 2;
    // Spread along x, no two are neighbors: only the test budget stops them.
    let position: Vec<Vec3> = (0..n)
        .map(|i| Vec3::new(i as f64 * 5e-5, 0.5, 0.5))
        .collect();
    let active: Vec<u32> = (0..n as u32).collect();
    assert_eq!(
        chrono_rs::sph::grid::neighbor_search_within(
            &p,
            &position,
            &vec![false; n],
            &active,
            usize::MAX
        ),
        Err(SearchError::InvalidInput)
    );
}

/// One search at the limits (the most markers and cells, all markers piled up until the pair limit
/// stops the search) holds less than 96 MiB besides its input.
#[test]
fn a_search_at_the_limits_stays_below_96_mib() {
    use chrono_rs::sph::grid::{MAX_SEARCH_CELLS, MAX_SEARCH_MARKERS};
    let (nx, ny) = (2048, (MAX_SEARCH_CELLS / 2048) as i32);
    let cell = 0.04;
    let p = SearchParams {
        grid: Grid::new(Vec3::ZERO, Vec3::splat(cell), [nx, ny, 1], [false; 3]).unwrap(),
        h: 0.02,
        h_multiplier: 2.0,
        eps_min_dis: 0.01,
        box_dims: Vec3::new(cell * f64::from(nx), cell * f64::from(ny), cell),
        compiled_quirks: false,
    };
    let n = MAX_SEARCH_MARKERS;
    let position = vec![Vec3::splat(0.02); n];
    let fluid = vec![true; n];
    let active: Vec<u32> = (0..n as u32).collect();
    let base = LIVE.with(Cell::get);
    PEAK.with(|p| p.set(base));
    let result = neighbor_search(&p, &position, &fluid, &active);
    let used = PEAK.with(Cell::get) - base;
    assert_eq!(result, Err(SearchError::InvalidInput));
    assert!(used < 96 << 20, "{} MiB", used >> 20);
}

/// calcHashD: a fluid marker fails 40 h outside the domain and not closer; a boundary marker is
/// binned into the edge cell however far out it lies.
#[test]
fn the_domain_margin_is_40_h_for_fluid_markers_only() {
    let c = &cases()[0];
    let p = &c.params;
    let low = c.origin.x - 40.0 * p.h;
    let fluid = c.active.iter().position(|&i| c.fluid[i as usize]).unwrap();
    let index = c.active[fluid];
    let mut moved = c.position.clone();
    moved[index as usize].x = low + 1e-9;
    assert!(neighbor_search(p, &moved, &c.fluid, &c.active).is_ok());
    moved[index as usize].x = low - 1e-9;
    assert_eq!(
        neighbor_search(p, &moved, &c.fluid, &c.active),
        Err(SearchError::OutOfDomain(index))
    );
    let wall = c.active.iter().position(|&i| !c.fluid[i as usize]).unwrap();
    let mut far = c.position.clone();
    far[c.active[wall] as usize].x = low - 100.0;
    assert!(neighbor_search(p, &far, &c.fluid, &c.active).is_ok());
}
