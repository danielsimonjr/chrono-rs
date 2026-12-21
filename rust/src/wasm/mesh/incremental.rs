//! Hold a private mesh between synchronous JS load callbacks. Only a
//! completed sequence can replace the live mesh.
use super::{index, read_node_links, Vec3, DATA, MESH};
use crate::truss::{IncrementalRun, IncrementalSettings, StaticTolerance};
use std::cell::RefCell;

thread_local! {
    static RUN:RefCell<Option<IncrementalRun>>=const { RefCell::new(None) };
}

fn emit(run: &IncrementalRun, data: &mut Vec<f64>) -> usize {
    let report = &run.report;
    let last = report.increments.last();
    data.clear();
    data.extend([
        run.scale(),
        last.map_or(0., |s| s.iterations as f64),
        last.map_or(0., |s| s.reductions as f64),
        f64::from(last.is_some_and(|s| s.converged)),
        report.positions.len() as f64,
    ]);
    for v in report.positions.iter().chain(&report.reactions) {
        data.extend([v.x, v.y, v.z]);
    }
    data.len()
}

fn begin(data: &[f64], method: u32) -> Option<IncrementalRun> {
    let (&[steps, limit, relative, absolute, damping, adaptive, delay, growth_tolerance], pairs) =
        data.split_first_chunk::<8>()?;
    if !pairs.len().is_multiple_of(2) || !matches!(adaptive, 0. | 1.) {
        return None;
    }
    let tolerance = match method {
        0 => StaticTolerance::Correction { relative, absolute },
        1 => StaticTolerance::Residual(absolute),
        _ => return None,
    };
    let settings = IncrementalSettings {
        incremental_steps: index(steps)?,
        max_iterations: index(limit)?,
        tolerance,
        damping,
        adaptive_newton: adaptive == 1.,
        initial_delay: index(delay)?,
        growth_tolerance,
    };
    let links = read_node_links(pairs)?;
    MESH.with_borrow(|mesh| IncrementalRun::new(mesh, settings, &links).ok())
}

#[no_mangle]
pub extern "C" fn mesh_incremental_begin(method: u32) -> usize {
    RUN.with_borrow_mut(|slot| {
        DATA.with_borrow_mut(|data| {
            if slot.is_some() {
                return 0;
            }
            let Some(run) = begin(data, method) else {
                return 0;
            };
            let n = emit(&run, data);
            *slot = Some(run);
            n
        })
    })
}

#[no_mangle]
pub extern "C" fn mesh_incremental_step() -> usize {
    RUN.with_borrow_mut(|slot| {
        DATA.with_borrow_mut(|data| {
            let Some(run) = slot.as_mut() else {
                return 0;
            };
            let (rows, extra) = data.as_chunks::<4>();
            if !extra.is_empty() {
                return 0;
            }
            let Some(edits) = rows
                .iter()
                .map(|&[id, x, y, z]| Some((index(id)?, Vec3::new(x, y, z))))
                .collect::<Option<Vec<_>>>()
            else {
                return 0;
            };
            if run.advance(&edits).is_err() {
                return 0;
            }
            emit(run, data)
        })
    })
}

#[no_mangle]
pub extern "C" fn mesh_incremental_finish(commit: u32) -> bool {
    RUN.with_borrow_mut(|slot| {
        let Some(run) = slot.take() else {
            return false;
        };
        match commit {
            0 => true,
            1 => MESH.with_borrow_mut(|mesh| run.finish(mesh).is_ok()),
            _ => false,
        }
    })
}
