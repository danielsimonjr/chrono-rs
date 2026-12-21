use super::geometry::DATA;
use crate::{
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    synchrono::{VehicleState, WheeledChannel},
};
use std::cell::RefCell;

thread_local! {
    static CHANNEL: RefCell<Option<WheeledChannel>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn syn_wheeled_init(node: u32, agent: u32, wheels: usize, heartbeat: f64) -> bool {
    let Some(channel) = WheeledChannel::new([node, agent], wheels, heartbeat) else {
        return false;
    };
    CHANNEL.with(|slot| slot.replace(Some(channel)));
    true
}

#[no_mangle]
pub extern "C" fn syn_wheeled_update(node: u32, agent: u32, time: f64) -> i32 {
    DATA.with_borrow(|data| {
        let (frames, rest) = data.as_chunks::<19>();
        if !rest.is_empty() || !(2..=257).contains(&frames.len()) {
            return None;
        }
        let mut frames = frames.iter().map(|r| {
            let v = |i: usize| Vec3::new(r[i], r[i + 1], r[i + 2]);
            MovingFrame {
                frame: Frame {
                    position: v(0),
                    rotation: Quat::new(r[3], r[4], r[5], r[6]),
                },
                velocity: v(7),
                angular_velocity: v(10),
                acceleration: v(13),
                angular_acceleration: v(16),
            }
        });
        let state = VehicleState {
            source: [node, agent],
            time,
            chassis: frames.next()?,
            wheels: frames.collect(),
        };
        CHANNEL.with_borrow_mut(|slot| slot.as_mut()?.synchronize(state))
    })
    .map_or(-1, i32::from)
}

fn pose(data: &mut Vec<f64>, frame: Frame) {
    let p = frame.position;
    let q = frame.rotation;
    data.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
}

#[no_mangle]
pub extern "C" fn syn_wheeled_latest() -> usize {
    CHANNEL
        .with_borrow(|slot| {
            let state = slot.as_ref()?.latest()?;
            DATA.with_borrow_mut(|data| {
                data.clear();
                data.push(state.time);
                for m in std::iter::once(&state.chassis).chain(&state.wheels) {
                    pose(data, m.frame);
                    let rate = m.quaternion_rate()?;
                    for (v, q) in [(m.velocity, rate.dt()), (m.acceleration, rate.dt2())] {
                        data.extend([v.x, v.y, v.z, q.w, q.x, q.y, q.z]);
                    }
                    for v in [m.angular_velocity, m.angular_acceleration] {
                        data.extend([v.x, v.y, v.z]);
                    }
                }
                Some(data.len())
            })
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn syn_wheeled_pose(time: f64) -> usize {
    CHANNEL
        .with_borrow(|slot| {
            let sample = slot.as_ref()?.pose_at(time)?;
            Some(DATA.with_borrow_mut(|data| {
                data.clear();
                pose(data, sample.chassis);
                for wheel in sample.wheels {
                    pose(data, wheel);
                }
                data.len()
            }))
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn syn_wheeled_next() -> f64 {
    CHANNEL
        .with_borrow(|slot| slot.as_ref()?.next_sync())
        .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn syn_wheeled_disconnect() {
    CHANNEL.with_borrow_mut(|slot| {
        if let Some(channel) = slot {
            channel.disconnect();
        }
    });
}

#[no_mangle]
pub extern "C" fn syn_wheeled_reset() {
    CHANNEL.with_borrow_mut(|slot| {
        if let Some(channel) = slot {
            channel.reset();
        }
    });
}
