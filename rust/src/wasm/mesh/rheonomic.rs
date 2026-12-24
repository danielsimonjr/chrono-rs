//! Retain private Newton state between synchronous JS motion callbacks.
use super::{index, read_node_links, Vec3, DATA, MESH};
use crate::truss::{NodeMotion, RheonomicRun, RheonomicSettings, StaticTolerance};
use std::cell::RefCell;

thread_local! {
    static RUN: RefCell<Option<RheonomicRun>> = const{RefCell::new(None)};
}

fn emit(run: &RheonomicRun, data: &mut Vec<f64>) -> usize {
    let report = &run.report;
    data.clear();
    data.extend([
        report.calls as f64,
        report.iterations as f64,
        f64::from(report.converged),
        report.positions.len() as f64,
    ]);
    emit_values(data, &report.positions, &report.reactions, &report.motion)
}

fn emit_values(
    data: &mut Vec<f64>,
    positions: &[Vec3],
    reactions: &[Vec3],
    motion: &[NodeMotion],
) -> usize {
    for v in positions.iter().chain(reactions) {
        data.extend([v.x, v.y, v.z]);
    }
    for m in motion {
        let v = m.velocity;
        let a = m.acceleration;
        data.extend([v.x, v.y, v.z, a.x, a.y, a.z]);
    }
    data.len()
}

fn settings(method: u32, limit: f64, relative: f64, absolute: f64) -> Option<RheonomicSettings> {
    let max_iterations = index(limit)?;
    let tolerance = match method {
        0 => StaticTolerance::Correction { relative, absolute },
        1 => StaticTolerance::Residual(absolute),
        _ => return None,
    };
    Some(RheonomicSettings {
        max_iterations,
        tolerance,
    })
}

/// Rows contain the two node indices followed by the three Ct components.
#[no_mangle]
pub extern "C" fn mesh_automatic_rheonomic(
    method: u32,
    limit: f64,
    relative: f64,
    absolute: f64,
) -> usize {
    let Some(settings) = settings(method, limit, relative, absolute) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        let (rows, extra) = data.as_chunks::<5>();
        if !extra.is_empty() {
            return 0;
        }
        let mut links = Vec::with_capacity(rows.len());
        let mut ct = Vec::with_capacity(rows.len());
        for &[a, b, x, y, z] in rows {
            let (Some(a), Some(b)) = (index(a), index(b)) else {
                return 0;
            };
            links.push([a, b]);
            ct.push(Vec3::new(x, y, z));
        }
        let Ok(report) =
            MESH.with_borrow_mut(|mesh| mesh.do_automatic_rheonomic(settings, &links, &ct))
        else {
            return 0;
        };
        data.clear();
        data.extend([
            report.position_solves as f64,
            report.velocity_solves as f64,
            f64::from(report.converged),
            report.positions.len() as f64,
        ]);
        emit_values(data, &report.positions, &report.reactions, &report.motion)
    })
}

#[no_mangle]
pub extern "C" fn mesh_rheonomic_begin(
    method: u32,
    limit: f64,
    relative: f64,
    absolute: f64,
) -> usize {
    let Some(settings) = settings(method, limit, relative, absolute) else {
        return 0;
    };
    RUN.with_borrow_mut(|slot| {
        DATA.with_borrow_mut(|data| {
            if slot.is_some() || !data.len().is_multiple_of(2) {
                return 0;
            }
            let Some(links) = read_node_links(data) else {
                return 0;
            };
            let Ok(run) = MESH.with_borrow(|mesh| RheonomicRun::new(mesh, settings, &links)) else {
                return 0;
            };
            let n = emit(&run, data);
            *slot = Some(run);
            n
        })
    })
}

#[no_mangle]
pub extern "C" fn mesh_rheonomic_step() -> usize {
    RUN.with_borrow_mut(|slot| {
        DATA.with_borrow_mut(|data| {
            let Some(run) = slot.as_mut() else {
                return 0;
            };
            let (rows, extra) = data.as_chunks::<6>();
            if !extra.is_empty() || rows.len() != run.report.positions.len() {
                return 0;
            }
            let motion = rows
                .iter()
                .map(|&[u, v, w, x, y, z]| NodeMotion {
                    velocity: Vec3::new(u, v, w),
                    acceleration: Vec3::new(x, y, z),
                })
                .collect();
            if run.advance(motion).is_err() {
                return 0;
            }
            emit(run, data)
        })
    })
}

#[no_mangle]
pub extern "C" fn mesh_rheonomic_finish(commit: u32) -> bool {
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
