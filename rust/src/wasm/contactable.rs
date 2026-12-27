//! ChContactable of the bodies of the world (`physics::BodyContactable`). Vectors pass through the values buffer of
//! `mesh_values` and `output_buffer`, archives through the text buffers.
use super::any_geometry::output;
use super::collision_model::write_model;
use super::collision_shape::write_state;
use super::geometry::{fields, DATA, INPUT};
use super::WORLD;
use crate::math::Vec3;

/// Largest system vector of one query, in numbers.
const MAX_VECTOR: usize = 1 << 20;

fn vec3(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

/// One query of body `body` as a ChContactable. Reads the values buffer, writes the result there and returns its
/// length, or -1 with the buffer unchanged. `operation`:
/// 0 the type code, the numbers of position and speed coordinates, active (0 or 1), the mass, the physics item, the
///   collision model frame (7), the position state (7) and the speed state (6);
/// 1 ContactableIncrementState of x (7) by dw (6);
/// 2 GetContactPoint and GetContactPointSpeed of a local point (3) for x (7) and w (6), with `flag` as compiled;
/// 3 GetContactPointSpeed of a world point (3);
/// 4 ContactForceLoadResidual_F of a force (3) and torque (3) at a world point (3) into the residual that follows;
/// 5 ContactComputeQ of a force (3) and torque (3) at a world point (3) for x (7) into the vector that follows, from
///   the entry `offset`;
/// 6 ComputeJacobianForContactPart at a world point (3) with the normal, U and V axes (9), `flag` for the second
///   object: the rows N, U and V (18);
/// 7 ComputeJacobianForRollingContactPart with the axes (9), `flag` for the second object (18).
///
/// The vectors of 4 and 5 hold at most 2^20 numbers.
#[no_mangle]
pub extern "C" fn body_contactable(body: usize, operation: u32, flag: u32, offset: usize) -> i32 {
    let run = || {
        let flag = (flag <= 1).then_some(flag == 1)?;
        WORLD.with_borrow(|world| {
            let c = world.contactable(body)?;
            DATA.with_borrow(|d| {
                let exact = |n: usize| (d.len() == n).then_some(());
                let xyz = |p: Vec3| [p.x, p.y, p.z];
                Some(match operation {
                    0 => {
                        let mut out = vec![
                            f64::from(c.contactable_type().code()),
                            c.num_coords_pos() as f64,
                            c.num_coords_vel() as f64,
                            f64::from(u8::from(c.is_contact_active())),
                            c.contactable_mass(),
                            c.physics_item() as f64,
                        ];
                        out.extend(fields(c.collision_model_frame()));
                        out.extend(c.state_block_pos());
                        out.extend(c.state_block_vel());
                        out
                    }
                    1 => {
                        exact(13)?;
                        c.increment_state(&d[..7], &d[7..]).ok()?.to_vec()
                    }
                    2 => {
                        exact(16)?;
                        let (p, x, w) = (vec3(d), &d[3..10], &d[10..]);
                        let c = c.with_compiled_quirks(flag);
                        let point = c.contact_point(p, x).ok()?;
                        let speed = c.contact_point_speed(p, x, w).ok()?;
                        [xyz(point), xyz(speed)].concat()
                    }
                    3 => {
                        exact(3)?;
                        xyz(c.contact_point_speed_abs(vec3(d)).ok()?).to_vec()
                    }
                    4 => {
                        let mut r = d.get(9..).filter(|r| r.len() <= MAX_VECTOR)?.to_vec();
                        c.load_residual_f(vec3(d), vec3(&d[3..]), vec3(&d[6..]), &mut r)
                            .ok()?;
                        r
                    }
                    5 => {
                        let mut q = d.get(16..).filter(|q| q.len() <= MAX_VECTOR)?.to_vec();
                        let (f, t, p) = (vec3(d), vec3(&d[3..]), vec3(&d[6..]));
                        c.compute_q(f, t, p, &d[9..16], &mut q, offset).ok()?;
                        q
                    }
                    6 | 7 => {
                        let first = if operation == 6 { 3 } else { 0 };
                        exact(first + 9)?;
                        let plane = [0, 3, 6].map(|k| vec3(&d[first + k..]));
                        let rows = if operation == 6 {
                            c.jacobian_for_contact_part(vec3(d), plane, flag)
                        } else {
                            c.jacobian_for_rolling_contact_part(plane, flag)
                        }
                        .ok()?;
                        [rows.n, rows.u, rows.v].concat()
                    }
                    _ => return None,
                })
            })
        })
    };
    let Some(out) = run() else {
        return -1;
    };
    let n = out.len() as i32;
    DATA.replace(out);
    n
}

/// GetCollisionModel of body `body`: the 19 values of `collision_model_state`, then the values of
/// `collision_shape_state` of its first shape; `body_collision_shape` gives any of them. Returns the length, 0 for a body without a collision model.
#[no_mangle]
pub extern "C" fn body_collision_model(body: usize) -> usize {
    let model = WORLD.with_borrow(|w| w.contactable(body)?.collision_model());
    let Some(model) = model else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        write_model(&model, out);
        if let Some(si) = model.shape_instances().first() {
            write_state(&si.shape, out);
        }
        out.len()
    })
}

/// ChContactable::ArchiveOut of body `body`: the length of the text, or 0.
#[no_mangle]
pub extern "C" fn body_contactable_archive(body: usize) -> usize {
    output(WORLD.with_borrow(|w| w.bodies().get(body)?.contactable_to_archive()))
}

/// ChContactable::ArchiveIn of body `body` from the byte input: 1, or 0 for text that it refuses.
#[no_mangle]
pub extern "C" fn body_contactable_from_archive(body: usize) -> u32 {
    let read = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        WORLD.with_borrow_mut(|w| {
            let known = w.contactable(body).is_some();
            Some(known && w.body_mut(body)?.contactable_from_archive(text))
        })
    });
    u32::from(read == Some(true))
}
