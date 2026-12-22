use super::{
    cosserat::{read_inertia, read_plasticity, SECTION},
    DATA,
};
use crate::{
    beam::cosserat::iga::{Acceleration, Iga, Krm, Node, Options},
    math::{Frame, Quat, Vec3},
};
use std::cell::RefCell;

thread_local! {
    static BEAM:RefCell<Option<Iga>>=const{RefCell::new(None)};
}

fn frame(&[x, y, z, w, i, j, k]: &[f64; 7]) -> Frame {
    Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(w, i, j, k),
    }
}

fn create(n: usize, points: usize, flags: u32, kind: u32, data: &[f64]) -> Option<Iga> {
    if !(2..=20).contains(&n) || flags > 15 {
        return None;
    }
    let (references, tail) = data.split_at_checked(7 * n)?;
    let reference = references
        .as_chunks::<7>()
        .0
        .iter()
        .map(frame)
        .collect::<Vec<_>>();
    let (knots, tail) = if flags & 1 != 0 {
        let (values, tail) = tail.split_at_checked(2 * n)?;
        (Some(values.to_vec()), tail)
    } else {
        (None, tail)
    };
    let (plasticity, tail) = if flags & 2 != 0 {
        let (parameters, tail) = tail.split_first_chunk::<20>()?;
        (Some(read_plasticity(parameters)?), tail)
    } else {
        (None, tail)
    };
    let options = Options {
        integration_points: (points != 0).then_some(points),
        gyroscopic: flags & 4 != 0,
        lumped_mass: flags & 8 != 0,
        plasticity,
    };
    let inertia = read_inertia(kind, tail)?;
    let section = SECTION.with_borrow(Clone::clone)?;
    Iga::new(&reference, knots, section, inertia, options)
}

#[no_mangle]
pub extern "C" fn iga_beam(n: usize, points: usize, flags: u32, kind: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(beam) = create(n, points, flags, kind, data) else {
            return 0;
        };
        data.clear();
        data.extend([beam.length(), beam.mass(), beam.integration_points() as f64]);
        data.extend_from_slice(beam.basis().knots());
        BEAM.with_borrow_mut(|slot| *slot = Some(beam));
        data.len()
    })
}

fn nodes(beam: &Iga, data: &[f64]) -> Option<Vec<Node>> {
    if data.len() != 13 * (beam.basis().degree() + 1) {
        return None;
    }
    data.as_chunks::<13>()
        .0
        .iter()
        .map(|row| {
            let (pose, &[vx, vy, vz, wx, wy, wz]) = row.split_last_chunk::<6>()?;
            Some(Node {
                frame: frame(pose.try_into().ok()?),
                velocity: Vec3::new(vx, vy, vz),
                spin: Vec3::new(wx, wy, wz),
            })
        })
        .collect()
}

#[no_mangle]
pub extern "C" fn iga_forces(commit: u32) -> usize {
    BEAM.with_borrow_mut(|slot| {
        let Some(beam) = slot else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            let Some(nodes) = nodes(beam, data) else {
                return 0;
            };
            let Some(response) = (match commit {
                0 => beam.trial(&nodes),
                1 => beam.advance(&nodes),
                _ => None,
            }) else {
                return 0;
            };
            data.clear();
            for load in response.loads {
                let (f, t) = (load.force, load.torque);
                data.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            for p in response.points {
                data.extend(p.strain);
                data.extend(p.stress);
            }
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn iga_checkpoint(restore: u32) -> usize {
    BEAM.with_borrow_mut(|slot| {
        let Some(beam) = slot else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            match restore {
                0 => *data = beam.checkpoint(),
                1 => {
                    if beam.restore(data).is_none() {
                        return 0;
                    }
                }
                _ => return 0,
            }
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn iga_gravity(x: f64, y: f64, z: f64) -> usize {
    BEAM.with_borrow(|slot| {
        DATA.with_borrow_mut(|data| {
            let Some(beam) = slot else { return 0 };
            let Some(nodes) = nodes(beam, data) else {
                return 0;
            };
            let Some(loads) = beam.gravity(&nodes, Vec3::new(x, y, z)) else {
                return 0;
            };
            data.clear();
            for load in loads {
                let (f, t) = (load.force, load.torque);
                data.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            data.len()
        })
    })
}

// The node records can be followed by world linear and local angular
// acceleration triples for every node. Inertia flags match cosserat_inertia.
#[no_mangle]
pub extern "C" fn iga_krm(
    stiffness: f64,
    damping: f64,
    mass: f64,
    delta: f64,
    flags: u32,
) -> usize {
    use crate::beam::cosserat::InertiaOptions;
    if flags > 7 {
        return 0;
    }
    BEAM.with_borrow(|slot| {
        DATA.with_borrow_mut(|data| {
            let Some(beam) = slot else { return 0 };
            let n = beam.basis().degree() + 1;
            let Some((input, extra)) = data.split_at_checked(13 * n) else {
                return 0;
            };
            if !extra.is_empty() && extra.len() != 6 * n {
                return 0;
            }
            let Some(nodes) = nodes(beam, input) else {
                return 0;
            };
            let a = extra
                .as_chunks::<6>()
                .0
                .iter()
                .map(|&[x, y, z, i, j, k]| Acceleration {
                    linear: Vec3::new(x, y, z),
                    angular: Vec3::new(i, j, k),
                })
                .collect::<Vec<_>>();
            let inertia = InertiaOptions {
                damping: flags & 1 != 0,
                stiffness: flags & 2 != 0,
                numerical: flags & 4 != 0,
            };
            let Some(h) = beam.krm(
                &nodes,
                &a,
                Krm {
                    stiffness,
                    damping,
                    mass,
                    delta,
                    inertia,
                },
            ) else {
                return 0;
            };
            *data = h;
            data.len()
        })
    })
}
