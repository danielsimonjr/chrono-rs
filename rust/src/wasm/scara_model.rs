//! One procedural SCARA model per WebAssembly instance.
use super::geometry::{fields, pose, DATA};
use crate::math::Vec3;
use crate::scara_model::ScaraModel;
use std::cell::RefCell;

thread_local! {
    static MODEL: RefCell<Option<ScaraModel>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn scara_model_create() -> i32 {
    DATA.with_borrow_mut(|data| {
        let &[h, l1, l2, d, l3, x, y, z, qw, qx, qy, qz, a, b, c, e, f] = data.as_slice() else {
            return -1;
        };
        let base = pose([x, y, z, qw, qx, qy, qz]);
        let Some(model) = ScaraModel::new([h, l1, l2, d, l3], base)
            .and_then(|model| model.with_masses([a, b, c, e, f]))
        else {
            return -1;
        };
        data.clear();
        data.push(model.mass());
        data.extend(model.kinematic_frames().into_iter().flat_map(fields));
        MODEL.with_borrow_mut(|slot| *slot = Some(model));
        data.len() as i32
    })
}

#[no_mangle]
pub extern "C" fn scara_model_sample() -> i32 {
    DATA.with_borrow_mut(|data| {
        let &[a, b, c, travel, x, y, z] = data.as_slice() else {
            return -1;
        };
        let Some(state) =
            MODEL.with_borrow(|slot| slot.as_ref()?.sample([a, b, c, travel], Vec3::new(x, y, z)))
        else {
            return -1;
        };
        data.clear();
        data.extend(state.bodies.into_iter().flat_map(fields));
        data.extend(state.markers.into_iter().flat_map(fields));
        let p = state.center_of_mass;
        data.extend([p.x, p.y, p.z, state.potential]);
        data.extend(state.compensation);
        data.len() as i32
    })
}
