//! Stage bytes in the same input buffer as geometry. Decode completely before
//! replacing the active state. The JavaScript wrapper copies the buffer out.
use super::{
    controller::PID, coupled::COUPLINGS, dem::SYSTEM, geometry::INPUT, shafts::TRAIN, WORLD,
};
use crate::{controller::Pid, dem::Dem, physics::System};

#[no_mangle]
pub extern "C" fn checkpoint_save(kind: u32) -> usize {
    let bytes = match kind {
        0 => WORLD.with_borrow(System::checkpoint),
        1 => PID.with_borrow(Pid::checkpoint),
        2 => SYSTEM.with_borrow(|sim| sim.as_ref()?.checkpoint()),
        3 => TRAIN.with_borrow(crate::shaft::checkpoint::save_train),
        4 => COUPLINGS.with_borrow(|c| {
            WORLD.with_borrow(|world| TRAIN.with_borrow(|train| c.checkpoint(world, train)))
        }),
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
    INPUT.with_borrow(|bytes| match kind {
        0 => {
            let Some(world) = System::from_checkpoint(bytes) else {
                return -1;
            };
            let count = world.bodies().len();
            WORLD.with(|slot| slot.replace(world));
            count as i32
        }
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
        3 => {
            let Some(train) = crate::shaft::checkpoint::load(bytes) else {
                return -1;
            };
            let count = train.shafts.len();
            TRAIN.with(|slot| slot.replace(train));
            count as i32
        }
        4 => {
            let Some((c, world, train)) = crate::coupled::Couplings::restore(bytes) else {
                return -1;
            };
            let count = world.bodies().len();
            WORLD.with(|slot| slot.replace(world));
            TRAIN.with(|slot| slot.replace(train));
            COUPLINGS.with(|slot| slot.replace(c));
            count as i32
        }
        _ => -1,
    })
}
