//! Standalone shaft examples accept both the legacy train and current world.
use chrono_rs::{
    physics::System,
    shaft::checkpoint::{load, save_train, Train},
};

pub fn restore(bytes: &[u8]) -> Option<Train> {
    if let Some(train) = load(bytes) {
        assert_eq!(save_train(&train)?, bytes);
        return Some(train);
    }
    let world = System::from_checkpoint(bytes)?;
    let train = world.shaft_train()?;
    if !world.bodies().is_empty() || world.shaft_ids().len() != train.shafts.len() {
        return None;
    }
    assert_eq!(world.checkpoint()?, bytes);
    Some(train.clone())
}
