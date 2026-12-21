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
