//! The vehicle examples advance separate solver inputs. Current Wasm checkpoints
//! keep those inputs in the world. Older examples wrote a coupled archive.
use chrono_rs::{coupled::Couplings, physics::System, shaft::checkpoint::Train};

pub fn restore(bytes: &[u8]) -> Option<(Couplings, System, Train)> {
    if let Some(parts) = Couplings::restore(bytes) {
        // Reject a nested world that already owns another train.
        return parts.1.shaft_train().is_none().then_some(parts);
    }
    let mut world = System::from_checkpoint(bytes)?;
    let links = world.shaft_couplings()?.clone();
    let train = world.shaft_train()?.clone();
    // The standalone train cannot represent removed slots. Detach the train
    // before the next coupled step so the world cannot advance it twice.
    if world.remove_all_shafts() != train.shafts.len() {
        return None;
    }
    Some((links, world, train))
}
