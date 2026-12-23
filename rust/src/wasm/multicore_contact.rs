//! One NSC rigid-contact batch per instance. DATA input contacts are
//! depth, cohesion, three friction coefficients and four compliances.
use super::geometry::DATA;
use crate::math::{Quat, Vec3};
use crate::multicore_contact::{smc, Contact, ContactBatch, Mode};
use std::cell::RefCell;

/// Contacts of one Wasm solve or build, and entries of each input matrix.
const WASM_CONTACTS: usize = 2048;
const WASM_ENTRIES: usize = 1 << 18;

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

/// The rigid contact rows of one multicore NSC step
/// (`ChConstraintRigidRigid`, `ComputeInvMassMatrix`, `M_invD`, `R_full`).
/// DATA holds 20 values per contact (bodies a and b, point on a, point on
/// b, normal, depth, sliding, rolling and spinning friction, cohesion and
/// four compliances), then 30 per body (position, wxyz rotation, active
/// flag, inverse mass, inverse inertia row by row, velocity and hf of six
/// values each). On success DATA receives the entry count of M^-1 D, then
/// R_full, b and E (one per row), M_invk (six per body) and the entries of
/// D^T and M^-1 D as (row, column, value); the function returns the entry
/// count of D^T. Impulses appended to DATA (one per row) add the contact
/// forces and torques of `CalculateContactForces`, six per body, at the end. It returns -1 and leaves DATA as it was on any error.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn multicore_rigid_rigid(
    layout: u32,
    contacts: u32,
    bodies: u32,
    dt: f64,
    alpha: f64,
    recovery_speed: f64,
    full_inertia: bool,
) -> i32 {
    use crate::collision::system::RigidContact;
    use crate::multicore_contact::constraints::{Body, RigidRigid, MAX_BODIES};
    let Some(layout) = mode(layout) else {
        return -1;
    };
    let (nc, nb) = (contacts as usize, bodies as usize);
    if nc > WASM_CONTACTS || nb > MAX_BODIES {
        return -1;
    }
    DATA.with_borrow_mut(|data| {
        let rows = layout.width() * nc;
        let with_gamma = data.len() == 20 * nc + 30 * nb + rows;
        if data.len() != 20 * nc + 30 * nb && !with_gamma {
            return -1;
        }
        let (list, rest) = data.split_at(20 * nc);
        let (states, gamma) = rest.split_at(30 * nb);
        let index = |v: f64| {
            ((0. ..MAX_BODIES as f64).contains(&v) && v.fract() == 0.).then_some(v as usize)
        };
        let mut rigid = Vec::with_capacity(nc);
        let mut materials = Vec::with_capacity(nc);
        for c in list.as_chunks::<20>().0 {
            let (Some(a), Some(b)) = (index(c[0]), index(c[1])) else {
                return -1;
            };
            let v = |k: usize| Vec3::new(c[k], c[k + 1], c[k + 2]);
            rigid.push(RigidContact {
                bodies: (a, b),
                point_a: v(2),
                point_b: v(5),
                normal: v(8),
                depth: c[11],
                ..RigidContact::default()
            });
            materials.push(Contact {
                friction: [c[12], c[13], c[14]],
                cohesion: c[15],
                compliance: [c[16], c[17], c[18], c[19]],
                ..Contact::default()
            });
        }
        let mut list = Vec::with_capacity(nb);
        let (mut v, mut hf) = (Vec::with_capacity(6 * nb), Vec::with_capacity(6 * nb));
        for s in states.as_chunks::<30>().0 {
            if s[7] != 0. && s[7] != 1. {
                return -1;
            }
            list.push(Body {
                position: Vec3::new(s[0], s[1], s[2]),
                rotation: Quat::new(s[3], s[4], s[5], s[6]),
                active: s[7] == 1.,
                inverse_mass: s[8],
                inverse_inertia: [
                    [s[9], s[10], s[11]],
                    [s[12], s[13], s[14]],
                    [s[15], s[16], s[17]],
                ],
            });
            v.extend_from_slice(&s[18..24]);
            hf.extend_from_slice(&s[24..30]);
        }
        let Some(built) = RigidRigid::new(
            layout,
            &rigid,
            &materials,
            &list,
            dt,
            alpha,
            recovery_speed,
            full_inertia,
        ) else {
            return -1;
        };
        let Some(m_invk) = built.free_velocity(&v, &hf) else {
            return -1;
        };
        let Some(r_full) = built.rhs(&m_invk) else {
            return -1;
        };
        let forces = if with_gamma {
            let Some(forces) = built.contact_forces(gamma, dt) else {
                return -1;
            };
            forces
        } else {
            Vec::new()
        };
        let flat = |entries: &[(usize, usize, f64)]| {
            entries
                .iter()
                .flat_map(|&(i, j, x)| [i as f64, j as f64, x])
                .collect::<Vec<_>>()
        };
        data.clear();
        data.push(built.m_inv_d().len() as f64);
        data.extend_from_slice(&r_full);
        data.extend_from_slice(built.bias());
        data.extend_from_slice(built.problem().compliance());
        data.extend_from_slice(&m_invk);
        data.extend(flat(built.d_t()));
        data.extend(flat(built.m_inv_d()));
        data.extend_from_slice(&forces);
        built.d_t().len() as i32
    })
}

/// One `ChSolverMulticore*` solve of a rigid contact Schur problem. DATA
/// holds the contacts (sliding, rolling, spinning friction, cohesion), the
/// `nd` entries of D^T and the `nm` entries of M^-1 D as (row, column,
/// value) in storage order, then E, the stage right-hand side and the
/// initial impulses, one value per row each. On success DATA receives the
/// returned and performed iteration counts, residual, objective, the
/// impulses and both histories, and the function returns the history
/// length; it returns -1 and leaves DATA as it was on any error.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn multicore_solve(
    layout: u32,
    contacts: u32,
    dof: u32,
    nd: u32,
    nm: u32,
    kind: u32,
    stage: u32,
    iterations: u32,
    tol_speed: f64,
) -> i32 {
    use crate::multicore_contact::settings::{SolverSettings, SolverType};
    use crate::multicore_contact::solver::SchurProblem;
    let kinds = [
        SolverType::Apgd,
        SolverType::ApgdRef,
        SolverType::Bb,
        SolverType::Spgqp,
        SolverType::Jacobi,
        SolverType::GaussSeidel,
        SolverType::ConjugateGradient,
        SolverType::MinRes,
    ];
    let (Some(layout), Some(stage), Some(&kind)) =
        (mode(layout), mode(stage), kinds.get(kind as usize))
    else {
        return -1;
    };
    let (nc, nd, nm) = (contacts as usize, nd as usize, nm as usize);
    if nc > WASM_CONTACTS || nd > WASM_ENTRIES || nm > WASM_ENTRIES || !tol_speed.is_finite() {
        return -1;
    }
    let rows = layout.width() * nc;
    DATA.with_borrow_mut(|data| {
        if data.len() != 4 * nc + 3 * (nd + nm) + 3 * rows {
            return -1;
        }
        let (list, rest) = data.split_at(4 * nc);
        let (d_t, rest) = rest.split_at(3 * nd);
        let (m_inv_d, rest) = rest.split_at(3 * nm);
        let (e, rest) = rest.split_at(rows);
        let (r, start) = rest.split_at(rows);
        let index =
            |v: f64| ((0. ..2_147_483_648.).contains(&v) && v.fract() == 0.).then_some(v as usize);
        let entries = |flat: &[f64]| -> Option<Vec<(usize, usize, f64)>> {
            flat.as_chunks::<3>()
                .0
                .iter()
                .map(|&[i, j, v]| Some((index(i)?, index(j)?, v)))
                .collect()
        };
        let contacts: Vec<[f64; 4]> = list.as_chunks::<4>().0.to_vec();
        let (Some(d_t), Some(m_inv_d)) = (entries(d_t), entries(m_inv_d)) else {
            return -1;
        };
        let Some(problem) = SchurProblem::new(layout, &contacts, dof as usize, &d_t, &m_inv_d, e)
        else {
            return -1;
        };
        let settings = SolverSettings {
            tol_speed,
            ..SolverSettings::default()
        };
        let mut gamma = start.to_vec();
        let Some(out) = problem.solve(kind, stage, iterations as usize, r, &mut gamma, &settings)
        else {
            return -1;
        };
        let length = out.maxd_hist.len();
        data.clear();
        data.extend_from_slice(&[
            out.iterations as f64,
            out.performed as f64,
            out.residual,
            out.objective,
        ]);
        data.extend_from_slice(&gamma);
        data.extend_from_slice(&out.maxd_hist);
        data.extend_from_slice(&out.maxdeltalambda_hist);
        length as i32
    })
}

/// Contact history of `multicore_smc_forces`, one set of slots per body.
fn smc_history() -> &'static std::thread::LocalKey<RefCell<Vec<smc::Slot>>> {
    thread_local! {
        static HISTORY: RefCell<Vec<smc::Slot>> = const { RefCell::new(Vec::new()) };
    }
    &HISTORY
}

/// Clear the SMC contact history for `bodies` bodies.
#[no_mangle]
pub extern "C" fn multicore_smc_reset(bodies: usize) -> bool {
    let Some(history) = smc::new_history(bodies) else {
        return false;
    };
    smc_history().set(history);
    true
}

/// SMC settings from the codes of `multicore_smc_forces`, or `None` for an unknown code.
#[allow(clippy::too_many_arguments)]
fn smc_settings(
    model: u32,
    adhesion: u32,
    displacement: u32,
    properties: u32,
    characteristic: f64,
    slip: f64,
    roll: f64,
    spin: f64,
    step: f64,
) -> Option<smc::Settings> {
    Some(smc::Settings {
        model: [
            smc::ForceModel::Hooke,
            smc::ForceModel::Hertz,
            smc::ForceModel::PlainCoulomb,
            smc::ForceModel::Flores,
        ]
        .get(model as usize)
        .copied()?,
        adhesion: [
            smc::AdhesionModel::Constant,
            smc::AdhesionModel::Dmt,
            smc::AdhesionModel::Perko,
        ]
        .get(adhesion as usize)
        .copied()?,
        displacement: [
            smc::Displacement::None,
            smc::Displacement::OneStep,
            smc::Displacement::MultiStep,
        ]
        .get(displacement as usize)
        .copied()?,
        use_material_properties: match properties {
            0 => false,
            1 => true,
            _ => return None,
        },
        characteristic_velocity: characteristic,
        min_slip_velocity: slip,
        min_roll_velocity: roll,
        min_spin_velocity: spin,
        step,
    })
}

/// Bodies and contacts of the DATA layout of `multicore_smc_forces`.
fn smc_inputs(data: &[f64]) -> Option<(Vec<smc::Body>, Vec<smc::Contact>)> {
    let index = |v: f64| (v.fract() == 0. && (0. ..1e12).contains(&v)).then_some(v as usize);
    let v3 = |r: &[f64]| Vec3::new(r[0], r[1], r[2]);
    let count = index(*data.first()?)?;
    if count > smc::MAX_SMC_BODIES {
        return None;
    }
    let (body_rows, tail) = data.get(1..1 + 14 * count)?.as_chunks::<14>();
    debug_assert!(tail.is_empty());
    let bodies: Vec<smc::Body> = body_rows
        .iter()
        .map(|r| smc::Body {
            mass: r[0],
            position: v3(&r[1..]),
            rotation: Quat::new(r[4], r[5], r[6], r[7]),
            velocity: v3(&r[8..]),
            angular_velocity: v3(&r[11..]),
        })
        .collect();
    let (rows, tail) = data[1 + 14 * count..].as_chunks::<28>();
    if !tail.is_empty() || rows.len() > smc::MAX_SMC_CONTACTS {
        return None;
    }
    let contacts = rows
        .iter()
        .map(|r| {
            Some(smc::Contact {
                bodies: [index(r[0])?, index(r[1])?],
                shapes: [index(r[2])?, index(r[3])?],
                material: smc::Material {
                    friction: [r[4], r[5], r[6]],
                    young: r[7],
                    shear: r[8],
                    adhesion: [r[9], r[10], r[11]],
                    restitution: r[12],
                    user: [r[13], r[14], r[15], r[16]],
                },
                point_a: v3(&r[17..]),
                point_b: v3(&r[20..]),
                normal: v3(&r[23..]),
                depth: r[26],
                effective_radius: r[27],
            })
        })
        .collect::<Option<Vec<_>>>()?;
    Some((bodies, contacts))
}

/// ChIterativeSolverMulticoreSMC contact forces (`host_CalcContactForces`). DATA input is the
/// body count, 14 values per body (mass, position, rotation wxyz, velocity, local angular
/// velocity), then 28 values per contact (bodies, shapes, friction 3, E, G, adhesion 3,
/// restitution, kn, kt, gn, gt, two points, normal, depth, radius). DATA output is force on
/// body A, both torques, nine values per contact, then the overflow count. The history keeps
/// every slot. Returns the output length, or -1 leaving DATA and the history unchanged.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn multicore_smc_forces(
    model: u32,
    adhesion: u32,
    displacement: u32,
    properties: u32,
    characteristic: f64,
    slip: f64,
    roll: f64,
    spin: f64,
    step: f64,
) -> i32 {
    let Some(settings) = smc_settings(
        model,
        adhesion,
        displacement,
        properties,
        characteristic,
        slip,
        roll,
        spin,
        step,
    ) else {
        return -1;
    };
    smc_history().with_borrow_mut(|history| {
        DATA.with_borrow_mut(|data| {
            let Some((bodies, contacts)) = smc_inputs(data) else {
                return -1;
            };
            // Validation precedes every write, so a rejection leaves the history unchanged.
            let Some((forces, overflows)) =
                smc::contact_forces(&settings, &bodies, &contacts, history)
            else {
                return -1;
            };
            data.clear();
            data.reserve_exact(9 * forces.len() + 1);
            for f in &forces {
                for v in [f.force, f.torque[0], f.torque[1]] {
                    data.extend_from_slice(&[v.x, v.y, v.z]);
                }
            }
            data.push(overflows as f64);
            data.len() as i32
        })
    })
}

/// One step of `ChIterativeSolverMulticoreSMC::ProcessContacts`: the inputs of
/// `multicore_smc_forces`, with the multistep history released for the contacts that end.
/// DATA output is seven values per body in contact (body, total force, total torque in the
/// body frame), in increasing body order, then the overflow count. Returns the output length,
/// or -1 leaving DATA and the history unchanged.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn multicore_smc_step(
    model: u32,
    adhesion: u32,
    displacement: u32,
    properties: u32,
    characteristic: f64,
    slip: f64,
    roll: f64,
    spin: f64,
    step: f64,
) -> i32 {
    let Some(settings) = smc_settings(
        model,
        adhesion,
        displacement,
        properties,
        characteristic,
        slip,
        roll,
        spin,
        step,
    ) else {
        return -1;
    };
    smc_history().with_borrow_mut(|history| {
        DATA.with_borrow_mut(|data| {
            let Some((bodies, contacts)) = smc_inputs(data) else {
                return -1;
            };
            let Some(totals) = smc::body_forces(&settings, &bodies, &contacts, history) else {
                return -1;
            };
            data.clear();
            data.reserve_exact(7 * totals.body.len() + 1);
            for ((b, f), t) in totals.body.iter().zip(&totals.force).zip(&totals.torque) {
                data.extend_from_slice(&[*b as f64, f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            data.push(totals.overflows as f64);
            data.len() as i32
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
        Boxes::Prescribed,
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
        Boxes::Prescribed,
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
        Boxes::Single,
    )
}

/// Extended layout for 1–64 dynamic boxes. Inputs pack wall spin,
/// shape and mass properties separately. Output adds a box hit count
/// after solver diagnostics, then 19-component box hits after all states
/// and before the standard sphere contacts.
#[no_mangle]
pub extern "C" fn multicore_assembly_step(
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
        Boxes::Assembly,
    )
}

#[derive(PartialEq)]
enum Boxes {
    Prescribed,
    Single,
    Assembly,
}

fn sliding_step(
    count: usize,
    dt: f64,
    normal_iterations: usize,
    iterations: usize,
    spinning_iterations: Option<usize>,
    partitions: usize,
    mode: Boxes,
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
        let assembly = mode == Boxes::Assembly;
        let dynamic = mode != Boxes::Prescribed;
        if count > 4096 || (count == 0 && !assembly) {
            return None;
        }
        let (spheres, boxes) = records.split_at_checked(11 * count)?;
        let (boxes, properties) = if dynamic {
            let n = boxes.len().checked_sub(2)? / 23;
            if !(1..=64).contains(&n) || (!assembly && n != 1) || boxes.len() != 2 + 23 * n {
                return None;
            }
            boxes.split_at(2 + 16 * n)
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
        let mut box_hits = Vec::new();
        let result = if dynamic {
            let mut bodies: Vec<_> = properties
                .as_chunks::<7>()
                .0
                .iter()
                .enumerate()
                .map(|(i, &[mass, xx, yy, zz, xy, xz, yz])| DynamicBox {
                    shape: walls[i].shape,
                    orientation: walls[i].orientation,
                    velocity: walls[i].velocity,
                    angular_velocity: spin[i],
                    mass,
                    inertia: Vec3::new(xx, yy, zz),
                    inertia_xy: Vec3::new(xy, xz, yz),
                })
                .collect();
            let result =
                solver.step_assembly(&mut balls, &mut bodies, resistance, dt, partitions)?;
            for (i, body) in bodies.iter().enumerate() {
                walls[i].shape = body.shape;
                walls[i].orientation = body.orientation;
                walls[i].velocity = body.velocity;
                spin[i] = body.angular_velocity;
            }
            box_hits = result.box_hits;
            result.solution
        } else if extended {
            solver.step_rotating(&mut balls, &mut walls, &spin, resistance, dt, partitions)?
        } else {
            solver.step(&mut balls, &mut walls, dt, partitions)?
        };
        data.clear();
        data.try_reserve_exact(
            5 + count * 9 + walls.len() * 13 + 13 * result.hits.len() + 19 * box_hits.len(),
        )
        .ok()?;
        data.extend([
            result.iterations[0] as f64,
            result.iterations[1] as f64,
            result.residual,
        ]);
        if extended {
            data.push(result.spinning_iterations as f64);
        }
        if assembly {
            data.push(box_hits.len() as f64);
        }
        for b in balls {
            for v in [b.sphere.position, b.sphere.velocity, b.angular_velocity] {
                data.extend([v.x, v.y, v.z]);
            }
        }
        for (i, wall) in walls.into_iter().enumerate() {
            let p = wall.shape.center;
            data.extend([p.x, p.y, p.z]);
            if extended {
                let q = wall.orientation;
                data.extend([q.w, q.x, q.y, q.z]);
            }
            if dynamic {
                for v in [wall.velocity, spin[i]] {
                    data.extend([v.x, v.y, v.z]);
                }
            }
        }
        for h in box_hits {
            data.extend([
                h.boxes[0] as f64,
                h.boxes[1] as f64,
                h.gap,
                h.normal_impulse,
            ]);
            for v in [
                h.points[0],
                h.points[1],
                h.normal,
                h.impulse,
                h.angular_impulse,
            ] {
                data.extend([v.x, v.y, v.z]);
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
