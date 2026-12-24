use super::geometry::{fields, pose, DATA};
use crate::industrial_arm::{ArmDrive, DriveState, IndustrialArm, ToolWrench};
use crate::math::Vec3;
use std::cell::RefCell;

thread_local! {
    static DRIVE: RefCell<Option<ArmDrive>> = const { RefCell::new(None) };
    static ARM: RefCell<Option<IndustrialArm>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn industrial_arm_new() -> usize {
    let arm = DATA.with_borrow(|data| {
        let &[h, a, b, c, x, y, z, w, i, j, k, m1, m2, m3, m4, m5, m6, ref extra @ ..] =
            data.as_slice()
        else {
            return None;
        };
        let base = pose([x, y, z, w, i, j, k]);
        let arm = IndustrialArm::new([h, a, b, c], base)?.with_masses([m1, m2, m3, m4, m5, m6])?;
        match *extra {
            [] => Some(arm),
            [mass, ox, oy, oz, ix, iy, iz] => {
                arm.with_payload(mass, Vec3::new(ox, oy, oz), Vec3::new(ix, iy, iz))
            }
            _ => None,
        }
    });
    let Some(arm) = arm else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        for &f in arm.kinematics().absolute_frames() {
            data.extend(fields(f));
        }
        ARM.set(Some(arm));
        DRIVE.set(None);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn industrial_arm_sample() -> usize {
    let state = DATA.with_borrow(|data| {
        let &[a, b, c, d, e, f, x, y, z] = data.as_slice() else {
            return None;
        };
        ARM.with_borrow(|arm| arm.as_ref()?.sample([a, b, c, d, e, f], Vec3::new(x, y, z)))
    });
    let Some(state) = state else { return 0 };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(fields(state.tool));
        data.extend(state.compensation);
        for p in state.centers {
            data.extend([p.x, p.y, p.z]);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn industrial_arm_inverse() -> usize {
    let torques = DATA.with_borrow(|data| {
        let (input, extra) = data.split_at_checked(21)?;
        let ([joints, rates, accelerations], &[x, y, z]) = input.as_chunks::<6>() else {
            return None;
        };
        let load = match *extra {
            [] => ToolWrench::default(),
            [fx, fy, fz, mx, my, mz, dx, dy, dz] => ToolWrench {
                force: Vec3::new(fx, fy, fz),
                moment: Vec3::new(mx, my, mz),
                offset: Vec3::new(dx, dy, dz),
            },
            _ => return None,
        };
        ARM.with_borrow(|arm| {
            arm.as_ref()?.inverse_dynamics_loaded(
                *joints,
                *rates,
                *accelerations,
                Vec3::new(x, y, z),
                load,
            )
        })
    });
    let Some(torques) = torques else { return 0 };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(torques);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn industrial_arm_drive(x: f64, y: f64, z: f64) -> bool {
    let Some(drive) = ARM.with_borrow(|arm| arm.as_ref()?.torque_drive(Vec3::new(x, y, z))) else {
        return false;
    };
    DRIVE.set(Some(drive));
    true
}

fn snapshot(state: Option<DriveState>) -> usize {
    let Some(s) = state else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.push(s.time);
        data.extend(fields(s.tool));
        data.extend(s.joints);
        data.extend(s.rates);
        data.extend(s.drift);
        for v in s.reactions {
            data.extend([v.x, v.y, v.z]);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn industrial_arm_drive_state() -> usize {
    snapshot(DRIVE.with_borrow(|drive| drive.as_ref().map(ArmDrive::state)))
}

#[no_mangle]
pub extern "C" fn industrial_arm_drive_step(dt: f64) -> usize {
    let state = DATA.with_borrow(|data| {
        let torques = data.as_slice().try_into().ok()?;
        DRIVE.with_borrow_mut(|drive| drive.as_mut()?.step(dt, torques))
    });
    snapshot(state)
}
