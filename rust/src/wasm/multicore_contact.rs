//! One NSC rigid-contact batch per instance. DATA input contacts are
//! depth, cohesion, three friction coefficients and four compliances.
use super::geometry::DATA;
use crate::multicore_contact::{Contact, ContactBatch, Mode};
use std::cell::RefCell;

thread_local! {
    static CONTACTS: RefCell<Option<ContactBatch>>=const{RefCell::new(None)};
}

fn mode(code: u32) -> Option<Mode> {
    match code {
        0 => Some(Mode::Normal),
        1 => Some(Mode::Sliding),
        2 => Some(Mode::Spinning),
        _ => None,
    }
}

/// Replace the batch on success. DATA receives bias followed by diagonal.
#[no_mangle]
pub extern "C" fn multicore_contacts(code: u32, dt: f64, alpha: f64, recovery_speed: f64) -> bool {
    let batch = DATA.with_borrow_mut(|data| {
        let (rows, tail) = data.as_chunks::<9>();
        if !tail.is_empty() || rows.len() > 65_536 {
            return None;
        }
        let mode = mode(code)?;
        let contacts = rows
            .iter()
            .map(
                |&[depth, cohesion, slide, roll, spin, n, t, r, s]| Contact {
                    depth,
                    cohesion,
                    friction: [slide, roll, spin],
                    compliance: [n, t, r, s],
                },
            )
            .collect();
        let batch = ContactBatch::new(mode, contacts, dt, alpha, recovery_speed)?;
        data.clear();
        data.extend_from_slice(batch.bias());
        data.extend_from_slice(batch.diagonal());
        Some(batch)
    });
    let Some(batch) = batch else {
        return false;
    };
    CONTACTS.set(Some(batch));
    true
}

/// DATA contains the full packed impulse vector on both input and output.
#[no_mangle]
pub extern "C" fn multicore_project(stage: u32) -> bool {
    let Some(stage) = mode(stage) else {
        return false;
    };
    CONTACTS.with_borrow(|slot| {
        let Some(batch) = slot else {
            return false;
        };
        DATA.with_borrow_mut(|data| {
            let Some(projected) = batch.project(stage, data, 1) else {
                return false;
            };
            *data = projected;
            true
        })
    })
}

/// DATA input is gravity, envelope, recovery speed, then sphere records
/// (position, velocity, radius, mass) and fixed box records (center, half).
/// Output is sphere states (six each) and pre-step contacts (seven each).
#[no_mangle]
pub extern "C" fn multicore_spheres_step(
    count: usize,
    dt: f64,
    iterations: usize,
    partitions: usize,
) -> usize {
    use crate::math::Vec3;
    use crate::multicore_contact::spheres::{FixedBox, Partner, Settings, Sphere};
    DATA.with_borrow_mut(|data| {
        let [gx, gy, gz, envelope, recovery_speed, records @ ..] = &data[..] else {
            return None;
        };
        if !(1..=4096).contains(&count) {
            return None;
        }
        let (spheres, walls) = records.split_at_checked(8 * count)?;
        let (walls, rem) = walls.as_chunks::<6>();
        if !rem.is_empty() || walls.len() > 64 {
            return None;
        }
        let settings = Settings {
            gravity: Vec3::new(*gx, *gy, *gz),
            envelope: *envelope,
            recovery_speed: *recovery_speed,
            iterations,
        };
        let mut balls: Vec<_> = spheres
            .as_chunks::<8>()
            .0
            .iter()
            .map(|&[x, y, z, vx, vy, vz, radius, mass]| Sphere {
                position: Vec3::new(x, y, z),
                velocity: Vec3::new(vx, vy, vz),
                radius,
                mass,
            })
            .collect();
        let boxes: Vec<_> = walls
            .iter()
            .map(|&[x, y, z, hx, hy, hz]| FixedBox {
                center: Vec3::new(x, y, z),
                half: Vec3::new(hx, hy, hz),
            })
            .collect();
        let hits = settings.step(&mut balls, &boxes, dt, partitions)?;
        data.clear();
        data.try_reserve_exact(6 * count + 7 * hits.len()).ok()?;
        for s in balls {
            let (p, v) = (s.position, s.velocity);
            data.extend([p.x, p.y, p.z, v.x, v.y, v.z]);
        }
        for h in hits {
            let other = match h.partner {
                Partner::Sphere(i) => i as f64,
                Partner::Box(i) => -1. - i as f64,
            };
            let n = h.normal;
            data.extend([h.sphere as f64, other, n.x, n.y, n.z, h.gap, h.impulse]);
        }
        Some(data.len())
    })
    .unwrap_or(0)
}

/// DATA input: gravity, envelope, recovery, friction, tolerance, then
/// spheres (position, velocity, world angular velocity, radius, mass)
/// and walls (center, half lengths, orientation WXYZ, velocity).
/// Output: two iteration counts and residual, then nine-component sphere
/// states, wall centers and ten-component contact records.
#[no_mangle]
pub extern "C" fn multicore_sliding_step(
    count: usize,
    dt: f64,
    normal_iterations: usize,
    iterations: usize,
    partitions: usize,
) -> usize {
    sliding_step(
        count,
        dt,
        normal_iterations,
        iterations,
        None,
        partitions,
        false,
    )
}

/// Same records as multicore_sliding_step plus rolling and spinning
/// coefficients and a block of wall angular velocities between the
/// sphere and wall records. Zero spinning iterations disables resistance.
/// Output adds the spinning iteration count after residual, orientation
/// after each wall center and direct angular impulse after each hit.
#[no_mangle]
pub extern "C" fn multicore_rotating_step(
    count: usize,
    dt: f64,
    normal_iterations: usize,
    iterations: usize,
    spinning_iterations: usize,
    partitions: usize,
) -> usize {
    sliding_step(
        count,
        dt,
        normal_iterations,
        iterations,
        Some(spinning_iterations),
        partitions,
        false,
    )
}

/// Same as multicore_rotating_step with one box, followed by mass,
/// diagonal inertia and signed XY, XZ, YZ product entries. Output also
/// includes linear and angular velocity following the orientation.
#[no_mangle]
pub extern "C" fn multicore_dynamic_step(
    count: usize,
    dt: f64,
    normal_iterations: usize,
    iterations: usize,
    spinning_iterations: usize,
    partitions: usize,
) -> usize {
    sliding_step(
        count,
        dt,
        normal_iterations,
        iterations,
        Some(spinning_iterations),
        partitions,
        true,
    )
}

fn sliding_step(
    count: usize,
    dt: f64,
    normal_iterations: usize,
    iterations: usize,
    spinning_iterations: Option<usize>,
    partitions: usize,
    dynamic: bool,
) -> usize {
    use crate::math::{Quat, Vec3};
    use crate::multicore_contact::{
        sliding::{Ball, DynamicBox, Resistance, Sliding, Wall},
        spheres::{FixedBox, Partner, Settings, Sphere},
    };
    DATA.with_borrow_mut(|data| {
        let &[gx, gy, gz, envelope, recovery_speed, friction, tolerance, ref records @ ..] =
            &data[..]
        else {
            return None;
        };
        if !(1..=4096).contains(&count) {
            return None;
        }
        let (spheres, boxes) = records.split_at_checked(11 * count)?;
        let (boxes, mass_properties) = if dynamic {
            let (a, b) = boxes.split_at_checked(18)?;
            if b.len() != 7 {
                return None;
            }
            (a, b)
        } else {
            (boxes, &[][..])
        };
        let extended = spinning_iterations.is_some();
        let mut spin = Vec::new();
        let mut resistance = None;
        let boxes = if let Some(iterations) = spinning_iterations {
            let &[rolling, spinning, ref rows @ ..] = boxes else {
                return None;
            };
            let count = rows.len() / 16;
            if count > 64 || !rows.len().is_multiple_of(16) {
                return None;
            }
            let (angles, boxes) = rows.split_at(3 * count);
            spin.extend(
                angles
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .map(|&[x, y, z]| Vec3::new(x, y, z)),
            );
            if iterations > 0 {
                resistance = Some(Resistance {
                    rolling,
                    spinning,
                    iterations,
                });
            }
            boxes
        } else {
            boxes
        };
        let (boxes, tail) = boxes.as_chunks::<13>();
        if !tail.is_empty() || boxes.len() > 64 {
            return None;
        }
        let mut balls: Vec<_> = spheres
            .as_chunks::<11>()
            .0
            .iter()
            .map(|&[x, y, z, vx, vy, vz, wx, wy, wz, radius, mass]| Ball {
                sphere: Sphere {
                    position: Vec3::new(x, y, z),
                    velocity: Vec3::new(vx, vy, vz),
                    radius,
                    mass,
                },
                angular_velocity: Vec3::new(wx, wy, wz),
            })
            .collect();
        let mut walls: Vec<_> = boxes
            .iter()
            .map(|&[x, y, z, hx, hy, hz, w, i, j, k, vx, vy, vz]| Wall {
                shape: FixedBox {
                    center: Vec3::new(x, y, z),
                    half: Vec3::new(hx, hy, hz),
                },
                orientation: Quat::new(w, i, j, k),
                velocity: Vec3::new(vx, vy, vz),
            })
            .collect();
        let solver = Sliding {
            settings: Settings {
                gravity: Vec3::new(gx, gy, gz),
                envelope,
                recovery_speed,
                iterations,
            },
            friction,
            tolerance,
            normal_iterations,
        };
        let result = if dynamic {
            let &[mass, xx, yy, zz, xy, xz, yz] = mass_properties else {
                return None;
            };
            let mut body = DynamicBox {
                shape: walls[0].shape,
                orientation: walls[0].orientation,
                velocity: walls[0].velocity,
                angular_velocity: spin[0],
                mass,
                inertia: Vec3::new(xx, yy, zz),
                inertia_xy: Vec3::new(xy, xz, yz),
            };
            let result = solver.step_dynamic(&mut balls, &mut body, resistance, dt, partitions)?;
            walls[0].shape = body.shape;
            walls[0].orientation = body.orientation;
            walls[0].velocity = body.velocity;
            spin[0] = body.angular_velocity;
            result
        } else if extended {
            solver.step_rotating(&mut balls, &mut walls, &spin, resistance, dt, partitions)?
        } else {
            solver.step(&mut balls, &mut walls, dt, partitions)?
        };
        data.clear();
        data.try_reserve_exact(4 + count * 9 + walls.len() * 13 + 13 * result.hits.len())
            .ok()?;
        data.extend([
            result.iterations[0] as f64,
            result.iterations[1] as f64,
            result.residual,
        ]);
        if extended {
            data.push(result.spinning_iterations as f64);
        }
        for b in balls {
            for v in [b.sphere.position, b.sphere.velocity, b.angular_velocity] {
                data.extend([v.x, v.y, v.z]);
            }
        }
        for wall in walls {
            let p = wall.shape.center;
            data.extend([p.x, p.y, p.z]);
            if extended {
                let q = wall.orientation;
                data.extend([q.w, q.x, q.y, q.z]);
            }
            if dynamic {
                for v in [wall.velocity, spin[0]] {
                    data.extend([v.x, v.y, v.z]);
                }
            }
        }
        for h in result.hits {
            let c = h.contact;
            let other = match c.partner {
                Partner::Sphere(i) => i as f64,
                Partner::Box(i) => -1. - i as f64,
            };
            let (n, p) = (c.normal, h.impulse);
            data.extend([
                c.sphere as f64,
                other,
                n.x,
                n.y,
                n.z,
                c.gap,
                c.impulse,
                p.x,
                p.y,
                p.z,
            ]);
            if extended {
                let t = h.angular_impulse;
                data.extend([t.x, t.y, t.z]);
            }
        }
        Some(data.len())
    })
    .unwrap_or(0)
}
