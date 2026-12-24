use super::geometry::{DATA, INPUT};
use crate::profiler::Profiler;
use std::cell::RefCell;

thread_local! {
    static TREE: RefCell<Profiler> = RefCell::new(Profiler::new(0));
}

#[no_mangle]
pub extern "C" fn profile_update(op: u32, now: u64) -> bool {
    TREE.with_borrow_mut(|tree| {
        match op {
            0 => tree.reset(now),
            1 => INPUT.with_borrow(|input| {
                if input.len() > 4096 {
                    return None;
                }
                tree.start(std::str::from_utf8(input).ok()?, now)
            }),
            2 => tree.stop(now),
            3 => tree.increment_frame(),
            4 => tree.clear_nodes(),
            _ => None,
        }
        .is_some()
    })
}

#[no_mangle]
pub extern "C" fn profile_snapshot(now: u64) -> usize {
    TREE.with_borrow(|tree| {
        let Some(ms) = tree.elapsed_ms(now) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([ms as f64, tree.frames() as f64]);
            for entry in tree.entries() {
                out.extend([
                    entry.depth as f64,
                    entry.calls as f64,
                    entry.milliseconds as f64,
                    entry.name.len() as f64,
                ]);
                out.extend(entry.name.bytes().map(f64::from));
            }
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn profile_cursor(
    parent: usize,
    depth: usize,
    index: usize,
    op: u32,
    arg: usize,
) -> usize {
    TREE.with_borrow(|tree| {
        let Some(mut cursor) = crate::profiler::ProfileCursor::restore(tree, parent, depth, index)
        else {
            return 0;
        };
        match op {
            0 => {}
            1 => cursor.first(),
            2 => cursor.advance(),
            3 => {
                cursor.enter_child(arg);
            }
            4 => cursor.enter_parent(),
            _ => return 0,
        }
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend(cursor.indices().map(|i| i as f64));
            for entry in [Some(cursor.parent()), cursor.current()]
                .into_iter()
                .flatten()
            {
                out.extend([
                    entry.calls as f64,
                    entry.milliseconds as f64,
                    entry.name.len() as f64,
                ]);
                out.extend(entry.name.bytes().map(f64::from));
            }
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn profile_dump(parent: usize, depth: usize, spacing: usize, now: u64) -> i32 {
    let report = TREE.with_borrow(|tree| {
        crate::profiler::ProfileCursor::restore(tree, parent, depth, 0)?.dump(now, spacing)
    });
    let Some(report) = report else {
        return -1;
    };
    let n = report.len();
    INPUT.with(|p| p.replace(report.into_bytes()));
    n as i32
}
