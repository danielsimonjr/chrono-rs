//! Model and system bounds use the same XYZ layout.
use super::{geometry::DATA, WORLD};
use crate::geometry::Aabb;
use crate::physics::Error;

fn write(result: Result<Option<Aabb>, Error>) -> i32 {
    match result {
        Err(_) => -1,
        Ok(None) => 0,
        Ok(Some(Aabb { min, max })) => DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([min.x, min.y, min.z, max.x, max.y, max.z]);
            6
        }),
    }
}

#[no_mangle]
pub extern "C" fn model_bounds(id: usize, local: bool) -> i32 {
    write(WORLD.with_borrow(|s| s.model_bounds(id, local)))
}

#[no_mangle]
pub extern "C" fn collision_bounds() -> i32 {
    write(WORLD.with_borrow(|s| s.collision_bounds().map(Some)))
}
