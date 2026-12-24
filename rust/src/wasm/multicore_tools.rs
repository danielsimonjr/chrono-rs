//! The tools of the multicore module beside its systems: the text export of
//! ChDataManager.cpp, the named timers of ChTimerMulticore and the contact
//! force network of ChMulticoreVisualizationVSG.
use super::fmi_units::input_text;
use super::geometry::DATA;
use super::matrix::text;
use super::multicore_system::{code, put, SMC, SYSTEM};
use crate::math::Vec3;
use crate::multicore_contact::export::{export_current_system, print_matrix};
use crate::multicore_contact::force_network::{
    NetworkAnchor, NetworkColoring, NetworkOptions, NetworkRadius,
};
use crate::multicore_contact::timers::TimerSet;
use std::cell::RefCell;

thread_local! {
    static TIMERS: RefCell<TimerSet> = RefCell::new(TimerSet::default());
}

/// Longest name of a timer, bytes.
const MAX_NAME: usize = 256;

/// One text of `ExportCurrentSystem` after the last step of the NSC system
/// ([`export_current_system`]) by `file`: 0 `dump_r.dat`, 1 `dump_b.dat`, 2
/// `dump_fric.dat`, 3 `dump_D.dat`, 4 `dump_Minv.dat`, or 5 `PrintMatrix` of
/// M^-1. The text buffer receives it; returns its length, or -1 without a
/// step, for another `file` or a matrix past the limit of `PrintMatrix`.
#[no_mangle]
pub extern "C" fn multicore_nsc_export(file: u32) -> i32 {
    SYSTEM
        .with_borrow(|slot| {
            let sys = slot.as_ref()?;
            let out = if file == 5 {
                let rows = sys.last_rows()?;
                let n = rows.m_inv_rows();
                print_matrix(n, n, &rows.m_inv())?
            } else {
                let e = export_current_system(sys)?;
                let files = [e.r, e.b, e.friction, e.d_t, e.m_inv];
                files.into_iter().nth(file as usize)?
            };
            i32::try_from(text(out)).ok()
        })
        .unwrap_or(-1)
}

/// `AddTimer` with the name in the text buffer. False for a name that is
/// not UTF-8 or longer than 256 bytes, or past 4096 timers.
#[no_mangle]
pub extern "C" fn multicore_timer_add() -> bool {
    input_text(MAX_NAME).is_some_and(|name| TIMERS.with_borrow_mut(|t| t.add_timer(&name)))
}

/// `start` of the timer named in the text buffer at `now`, ns. False for an
/// unknown name.
#[no_mangle]
pub extern "C" fn multicore_timer_start(now: u64) -> bool {
    input_text(MAX_NAME).is_some_and(|name| TIMERS.with_borrow_mut(|t| t.start(&name, now)))
}

/// `stop` of the timer named in the text buffer at `now`, ns. False, with
/// nothing changed, for an unknown name or a time before the start.
#[no_mangle]
pub extern "C" fn multicore_timer_stop(now: u64) -> bool {
    input_text(MAX_NAME).is_some_and(|name| TIMERS.with_borrow_mut(|t| t.stop(&name, now)))
}

/// `GetTime` and `GetRuns` of the timer named in the text buffer at `now`,
/// ns: DATA receives the seconds, the runs and `total_timers`; returns 3, or
/// -1 for a time before the start. An unknown name reads as zero.
#[no_mangle]
pub extern "C" fn multicore_timer_read(now: u64) -> i32 {
    let read = |name: String| {
        TIMERS.with_borrow(|t| {
            let seconds = t.time(&name, now)?;
            Some(vec![
                seconds,
                f64::from(t.runs(&name)),
                t.total_timers() as f64,
            ])
        })
    };
    input_text(MAX_NAME).and_then(read).map_or(-1, put)
}

/// `Reset` of every timer.
#[no_mangle]
pub extern "C" fn multicore_timer_reset() {
    TIMERS.with_borrow_mut(TimerSet::reset);
}

/// The text of `PrintReport` at `now`, ns, into the text buffer; returns its
/// length, or -1 for a time before a start.
#[no_mangle]
pub extern "C" fn multicore_timer_report(now: u64) -> i32 {
    TIMERS
        .with_borrow(|t| t.report(now))
        .map_or(-1, |report| text(report) as i32)
}

// The options of multicore_system_force_network.
fn options(d: &[f64]) -> Option<NetworkOptions> {
    let &[coloring, ranged, r0, r1, kind, a, b, f0, f1, threshold, relative, longest, anchor, factor, slab, px, py, pz, nx, ny, nz, half, boxed, lx, ly, lz, hx, hy, hz] =
        d
    else {
        return None;
    };
    let flag = |v: f64| code(v, 2).map(|n| n == 1);
    Some(NetworkOptions {
        coloring: [
            NetworkColoring::NormalForce,
            NetworkColoring::CoulombRatio,
            NetworkColoring::TangentialDisplacement,
        ][code(coloring, 3)?],
        range: flag(ranged)?.then_some([r0, r1]),
        radius: match code(kind, 3)? {
            0 => NetworkRadius::Automatic,
            1 => NetworkRadius::Constant(a),
            _ => NetworkRadius::Scaled {
                radius: [a, b],
                force: [f0, f1],
            },
        },
        threshold,
        relative: flag(relative)?,
        max_half_length: longest,
        anchor: [NetworkAnchor::BodyCenter, NetworkAnchor::ShapeCenter][code(anchor, 2)?],
        size_factor: factor,
        slab: flag(slab)?.then_some((Vec3::new(px, py, pz), Vec3::new(nx, ny, nz), half)),
        region: flag(boxed)?.then_some((Vec3::new(lx, ly, lz), Vec3::new(hx, hy, hz))),
    })
}

/// The force network of the last step
/// ([`crate::multicore_contact::system::SystemNsc::force_network`]) of the
/// NSC or, with `smooth`, the smooth-contact system. DATA holds 29 values:
/// the coloring (0 normal force, 1 Coulomb ratio, 2 tangential
/// displacement), a range flag and the range (2), the radius kind (0
/// automatic, 1 constant, 2 scaled), two radii and two forces, the threshold
/// and its relative flag, the longest half-segment, the anchor (0 body, 1
/// shape), the size factor, a slab flag with its point, normal and
/// half-thickness, and a box flag with both corners. It receives the drawn
/// contacts, the range (2) and the median body size, then per half-segment
/// both ends, the value and the radius; returns the DATA length, or -1 with
/// DATA unchanged.
#[no_mangle]
pub extern "C" fn multicore_system_force_network(smooth: bool) -> i32 {
    let net = DATA.with_borrow(|d| options(d)).and_then(|o| {
        if smooth {
            SMC.with_borrow(|slot| slot.as_ref()?.force_network(&o))
        } else {
            SYSTEM.with_borrow(|slot| slot.as_ref()?.force_network(&o))
        }
    });
    net.map_or(-1, |n| {
        let mut out = Vec::with_capacity(4 + 8 * n.segments.len());
        out.extend([
            n.contacts as f64,
            n.range[0],
            n.range[1],
            n.median_body_size,
        ]);
        for s in &n.segments {
            out.extend([s.from.x, s.from.y, s.from.z, s.to.x, s.to.y, s.to.z]);
            out.extend([s.value, s.radius]);
        }
        put(out)
    })
}
