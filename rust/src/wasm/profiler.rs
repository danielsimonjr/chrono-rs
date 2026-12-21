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
