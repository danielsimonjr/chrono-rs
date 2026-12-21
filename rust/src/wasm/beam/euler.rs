use super::DATA;
use crate::{
    beam::euler::{Load, Motion, Section, Shape},
    math::Vec3,
};
use std::cell::RefCell;

thread_local! {
    static BEAM:RefCell<Option<Motion>>=const{RefCell::new(None)};
}

fn index(x: f64) -> Option<usize> {
    (x >= 0. && x < Motion::MAX_NODES as f64 && x.fract() == 0.).then_some(x as usize)
}

fn create(data: &[f64]) -> Option<Motion> {
    let (
        &[ax, ay, az, bx, by, bz, x, y, z, count, kind, width, height, density, young, shear, alpha, beta],
        tail,
    ) = data.split_first_chunk::<18>()?;
    let n = index(count)?;
    if tail.len() > n + 1 {
        return None;
    }
    let shape = match kind {
        0. if height == 0. => Shape::Circular { diameter: width },
        1. => Shape::Rectangular {
            width_y: width,
            width_z: height,
        },
        _ => return None,
    };
    let fixed = tail
        .iter()
        .copied()
        .map(index)
        .collect::<Option<Vec<_>>>()?;
    Motion::new(
        Vec3::new(ax, ay, az),
        Vec3::new(bx, by, bz),
        Vec3::new(x, y, z),
        n,
        Section {
            shape,
            density,
            young,
            shear,
            alpha,
            beta,
        },
        &fixed,
    )
}

#[no_mangle]
pub extern "C" fn euler_beam_init() -> bool {
    let Some(motion) = DATA.with_borrow(|data| create(data)) else {
        return false;
    };
    BEAM.with_borrow_mut(|slot| *slot = Some(motion));
    true
}

#[no_mangle]
pub extern "C" fn euler_beam_step(dt: f64) -> bool {
    BEAM.with_borrow_mut(|slot| {
        let Some(motion) = slot else {
            return false;
        };
        DATA.with_borrow(|data| {
            let Some((&[x, y, z], rows)) = data.split_first_chunk::<3>() else {
                return false;
            };
            let (rows, []) = rows.as_chunks::<6>() else {
                return false;
            };
            if !rows.is_empty() && rows.len() != motion.nodes().len() {
                return false;
            }
            let loads = rows
                .iter()
                .map(|&[a, b, c, u, v, w]| Load {
                    force: Vec3::new(a, b, c),
                    torque: Vec3::new(u, v, w),
                })
                .collect::<Vec<_>>();
            motion.step(dt, Vec3::new(x, y, z), &loads).is_some()
        })
    })
}

#[no_mangle]
pub extern "C" fn euler_beam_state() -> usize {
    BEAM.with_borrow(|slot| {
        let Some(motion) = slot else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            let xyz = |v: Vec3| [v.x, v.y, v.z];
            data.clear();
            data.push(motion.time());
            for n in motion.nodes() {
                data.extend(xyz(n.position));
                let q = n.rotation;
                data.extend([q.w, q.x, q.y, q.z]);
                for v in [n.velocity, n.spin, n.reaction.force, n.reaction.torque] {
                    data.extend(xyz(v));
                }
            }
            for ends in motion.internal_forces() {
                for load in ends {
                    data.extend(xyz(load.force));
                    data.extend(xyz(load.torque));
                }
            }
            data.len()
        })
    })
}
