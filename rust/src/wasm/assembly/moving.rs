//! Moving-frame calculations with no rigid body or simulation state.
use super::{frame_components, write_frame, Frame, MovingFrame, Quat, Vec3, DATA};

fn motion(data: &[f64]) -> Option<MovingFrame> {
    let f = frame_components(data)?;
    ((f.frame.rotation.norm() - 1.).abs() <= 1e-10).then_some(f)
}

fn vec3(data: &[f64], i: usize) -> Vec3 {
    Vec3::new(data[i], data[i + 1], data[i + 2])
}

fn quat(data: &[f64], i: usize) -> Quat {
    Quat::new(data[i], data[i + 1], data[i + 2], data[i + 3])
}

fn pose(data: &[f64]) -> Frame {
    Frame {
        position: vec3(data, 0),
        rotation: quat(data, 3),
    }
}

fn transform(data: &[f64], kind: u32) -> Option<MovingFrame> {
    if kind == 6 && data.len() == 21 {
        return MovingFrame::from_derivatives(
            pose(data),
            vec3(data, 7),
            quat(data, 10),
            vec3(data, 14),
            quat(data, 17),
        );
    }
    let (first, rest) = data.split_at_checked(19)?;
    let mut f = motion(first)?;
    Some(match kind {
        0 => f.to_world(motion(rest)?),
        1 => f.to_local(motion(rest)?),
        2 if rest.is_empty() => f.inverse(),
        3 | 4 if rest.len() == 7 => {
            let other = pose(rest);
            if !other.position.is_finite()
                || (other.rotation.norm() - 1.).abs() > 1e-10
                || !other.rotation.is_finite()
            {
                return None;
            }
            if kind == 4 {
                (f * other).into()
            } else {
                f.assign_pose(other);
                f
            }
        }
        5 if rest.is_empty() => MovingFrame::from_local_rates(
            f.frame,
            f.velocity,
            f.angular_velocity,
            f.acceleration,
            f.angular_acceleration,
        )?,
        _ => return None,
    })
}

fn query(data: &mut Vec<f64>, kind: u32) -> Option<usize> {
    let (first, rest) = data.split_at_checked(19)?;
    let f = motion(first)?;
    match kind {
        7 if rest.is_empty() => {
            let rates = f.quaternion_rate()?;
            let (v, a) = rates.local();
            let (dt, dt2) = f.rotation_matrix_derivatives()?;
            data.clear();
            for q in [rates.dt(), rates.dt2()] {
                data.extend([q.w, q.x, q.y, q.z]);
            }
            data.extend([v.x, v.y, v.z, a.x, a.y, a.z]);
            data.extend(dt.0.into_iter().flatten());
            data.extend(dt2.0.into_iter().flatten());
        }
        8 | 9 if rest.len() == 9 => {
            let (p, v, a) = (vec3(rest, 0), vec3(rest, 3), vec3(rest, 6));
            let point = if kind == 8 {
                [
                    f.frame.transform_point(p),
                    f.velocity_to_world(p, v),
                    f.acceleration_to_world(p, v, a),
                ]
            } else {
                [
                    f.frame.inverse_transform_point(p),
                    f.velocity_to_local(p, v),
                    f.acceleration_to_local(p, v, a),
                ]
            };
            if !point.iter().all(|v| v.is_finite()) {
                return None;
            }
            data.clear();
            for v in point {
                data.extend([v.x, v.y, v.z]);
            }
        }
        10 | 11 => {
            let (second, tail) = rest.split_at_checked(19)?;
            let other = motion(second)?;
            let equal = match (kind, tail) {
                (10, []) => f == other,
                (11, &[tol]) if tol.is_finite() && tol >= 0. => f.equals_within(other, tol),
                _ => return None,
            };
            data.clear();
            data.push(f64::from(equal));
        }
        _ => return None,
    }
    Some(data.len())
}

/// INPUT and OUTPUT share DATA. Frame layouts match moving_frame. Modes
/// 0–6 transform frames, 7 returns rotation derivatives and local rates,
/// 8–9 transform moving points, and 10–11 compare frames.
#[no_mangle]
pub extern "C" fn moving_frame_op(kind: u32) -> usize {
    if kind <= 6 {
        let result = DATA.with_borrow(|data| transform(data, kind));
        result.map_or(0, |f| write_frame(f, kind != 4))
    } else {
        DATA.with_borrow_mut(|data| query(data, kind)).unwrap_or(0)
    }
}
