//! Stage bytes in the same input buffer as geometry. Decode completely before
//! replacing the active state. The JavaScript wrapper copies the buffer out.
use super::{controller::PID, dem::SYSTEM, geometry::INPUT, WORLD};
use crate::{controller::Pid, dem::Dem, physics::System};

#[no_mangle]
pub extern "C" fn checkpoint_save(kind: u32) -> usize {
    let bytes = match kind {
        // Kinds 3 and 4 remain ABI aliases for the standalone and coupled callers.
        0 | 3 | 4 => WORLD
            .with_borrow(System::checkpoint)
            .and_then(super::wheeled_sync::wrap_checkpoint),
        1 => PID.with_borrow(Pid::checkpoint),
        2 => SYSTEM.with_borrow(|sim| sim.as_ref()?.checkpoint()),
        _ => None,
    };
    let Some(bytes) = bytes else { return 0 };
    let len = bytes.len();
    INPUT.with(|input| input.replace(bytes));
    len
}

#[no_mangle]
pub extern "C" fn checkpoint_buffer() -> *const u8 {
    INPUT.with_borrow(|bytes| bytes.as_ptr())
}

#[no_mangle]
pub extern "C" fn checkpoint_load(kind: u32) -> i32 {
    if kind == 5 {
        return super::peridynamics::load_checkpoint(INPUT.take());
    }
    INPUT.with_borrow(|bytes| match kind {
        0 | 3 | 4 => super::wheeled_sync::load_coupled(bytes, kind),
        1 => {
            let Some(pid) = Pid::from_checkpoint(bytes) else {
                return -1;
            };
            PID.with(|slot| slot.replace(pid));
            0
        }
        2 => {
            let Some(sim) = Dem::from_checkpoint(bytes) else {
                return -1;
            };
            let count = super::dem::export_particles(&sim);
            SYSTEM.with(|slot| slot.replace(Some(sim)));
            count as i32
        }
        _ => -1,
    })
}
