//! ChCheckpointASCII component state exchange through the instance's buffers.
use super::geometry::{DATA, INPUT};
use crate::{
    chrono_checkpoint::{BodyState, ComponentCheckpoint, MAX_ITEMS},
    math::{Quat, Vec3},
};

/// Output time and component counts followed by the raw 14 body fields,
/// three parent angular velocity components, and finally the shaft pairs.
#[no_mangle]
pub extern "C" fn chrono_checkpoint_read() -> i32 {
    let Some(state) =
        INPUT.with_borrow(|bytes| ComponentCheckpoint::parse(std::str::from_utf8(bytes).ok()?))
    else {
        return -1;
    };
    DATA.with_borrow_mut(|data| {
        let n = state.bodies.len();
        let m = state.shafts.len();
        data.clear();
        if data.try_reserve_exact(3 + 17 * n + 2 * m).is_err() {
            return -1;
        }
        data.extend([state.time, n as f64, m as f64]);
        for body in state.bodies {
            data.extend(body.fields());
            let v = body.angular_velocity();
            data.extend([v.x, v.y, v.z]);
        }
        data.extend(state.shafts.into_iter().flatten());
        data.len() as i32
    })
}

fn encode(time: f64, n: usize, m: usize, data: &[f64]) -> Option<String> {
    if n.checked_add(m)? > MAX_ITEMS || data.len() != 18 * n + 2 * m {
        return None;
    }
    let (rows, pairs) = data.split_at(18 * n);
    let mut bodies = Vec::with_capacity(n);
    for &[x, y, z, w, i, j, k, vx, vy, vz, dw, di, dj, dk, wx, wy, wz, mode] in
        rows.as_chunks::<18>().0
    {
        let position = Vec3::new(x, y, z);
        let orientation = Quat::new(w, i, j, k);
        let velocity = Vec3::new(vx, vy, vz);
        let spin = Vec3::new(wx, wy, wz);
        // Either angular representation is accepted. Preserve raw rates
        // on a read/write cycle and reject conflicting descriptions.
        let body = match mode {
            1. => BodyState::new(position, orientation, velocity, spin)?,
            2. | 3. => {
                let state = BodyState {
                    position,
                    orientation,
                    velocity,
                    orientation_rate: Quat::new(dw, di, dj, dk),
                };
                if mode == 3. {
                    // A finite vector can have a norm above f64::MAX.
                    let scale = wx.abs().max(wy.abs()).max(wz.abs()).max(1.);
                    if !spin.is_finite() || (state.angular_velocity() - spin).norm() > 1e-12 * scale
                    {
                        return None;
                    }
                }
                state
            }
            _ => return None,
        };
        bodies.push(body);
    }
    ComponentCheckpoint {
        time,
        bodies,
        shafts: pairs.as_chunks::<2>().0.to_vec(),
    }
    .to_ascii()
}

#[no_mangle]
pub extern "C" fn chrono_checkpoint_write(time: f64, bodies: usize, shafts: usize) -> i32 {
    let Some(text) = DATA.with_borrow(|data| encode(time, bodies, shafts, data)) else {
        return -1;
    };
    let size = text.len();
    INPUT.with(|slot| slot.replace(text.into_bytes()));
    size as i32
}
