//! Contact objects and containers of the world (`physics::NscContact`, `SmcContact`, `ContactContainer`), and the contact
//! hooks of its steps. Numbers pass through the values buffer of `mesh_values` and `output_buffer`. A hit has the 13
//! numbers of `contact_geometry`: bodies A and B, distance, effective radius, normal, point on A, point on B. Composite
//! materials (11 or 13) and materials (11 or 14) have the order of `contact_material_composite`.
use std::cell::RefCell;
use std::sync::atomic::{AtomicUsize, Ordering};

use super::assembly::write_hit;
use super::contact_material::{composite_nsc, composite_smc, nsc, smc};
use super::geometry::DATA;
use super::WORLD;
use crate::descriptor::{DescriptorRow, SystemDescriptor};
use crate::geometry::Contact;
use crate::math::Vec3;
use crate::multicore_contact::contacts::AddContactCallback;
use crate::physics::contact_material::{ContactMaterial, ContactMethod};
use crate::physics::{Composite, ContactContainer, Hit, NscContact, SmcContact, System};

/// Largest number of contact objects and containers, and of contacts in all containers.
const MAX_OBJECTS: usize = 256;
const MAX_CONTACTS: usize = 8192;
/// Largest vector of one call, in numbers.
const MAX_VECTOR: usize = 1 << 20;

enum Object {
    Nsc(NscContact),
    Smc(SmcContact),
    List(ContactContainer),
}

thread_local! {
    static OBJECTS: RefCell<Vec<Option<Object>>> = const { RefCell::new(Vec::new()) };
}

fn vec3(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

fn body(v: f64) -> Option<usize> {
    (v.fract() == 0. && (0. ..=f64::from(u32::MAX)).contains(&v)).then_some(v as usize)
}

fn read_hit(d: &[f64]) -> Option<Hit> {
    let d = d.get(..13)?;
    Some(Hit {
        a: body(d[0])?,
        b: body(d[1])?,
        contact: Contact {
            depth: d[2],
            effective_radius: d[3],
            normal: vec3(&d[4..]),
            point_a: vec3(&d[7..]),
            point_b: vec3(&d[10..]),
        },
    })
}

fn read_composite(method: ContactMethod, d: &[f64]) -> Option<Composite> {
    Some(match method {
        ContactMethod::Nsc => Composite::Nsc(composite_nsc(d)?),
        ContactMethod::Smc => Composite::Smc(composite_smc(d)?),
    })
}

fn composite_width(method: ContactMethod) -> usize {
    match method {
        ContactMethod::Nsc => 11,
        ContactMethod::Smc => 13,
    }
}

/// Two materials of the method, or None in the option for an empty slice.
fn read_materials(method: ContactMethod, d: &[f64]) -> Option<Option<[ContactMaterial; 2]>> {
    if d.is_empty() {
        return Some(None);
    }
    let read = |d: &[f64]| {
        Some(match method {
            ContactMethod::Nsc => ContactMaterial::Nsc(nsc(d)?),
            ContactMethod::Smc => ContactMaterial::Smc(smc(d)?),
        })
    };
    let (a, b) = d.split_at(d.len() / 2);
    Some(Some([read(a)?, read(b)?]))
}

fn extend(out: &mut Vec<f64>, vectors: impl IntoIterator<Item = Vec3>) {
    for v in vectors {
        out.extend([v.x, v.y, v.z]);
    }
}

fn write_rows(out: &mut Vec<f64>, rows: &[DescriptorRow]) {
    for row in rows {
        out.extend(row.variables.map(|v| v as f64));
        out.extend(row.jacobian.iter().flatten());
        out.extend([row.bias, row.flags.compliance(), row.lambda]);
    }
}

/// The hit (13), the plane (9), the origin and quaternion of the contact coordinates (7).
fn write_geometry(out: &mut Vec<f64>, hit: &Hit) {
    write_hit(out, hit);
    extend(out, hit.contact_plane());
    let c = hit.contact_coords();
    extend(out, [c.position]);
    out.extend([c.rotation.w, c.rotation.x, c.rotation.y, c.rotation.z]);
}

fn write_nsc(c: &NscContact) -> Vec<f64> {
    let mut out = Vec::new();
    write_geometry(&mut out, c.hit());
    extend(&mut out, [c.contact_force(), c.contact_torque()]);
    out.extend([
        c.friction(),
        c.rolling_friction().into(),
        c.spinning_friction().into(),
        f64::from(u8::from(c.reaction_cache().is_some())),
    ]);
    out.extend(c.reaction_cache().unwrap_or_default().map(f64::from));
    write_rows(&mut out, c.rows());
    out
}

fn write_smc(c: &SmcContact) -> Vec<f64> {
    let mut out = Vec::new();
    write_geometry(&mut out, c.hit());
    let forces = [
        c.contact_force(),
        c.contact_torque(),
        c.contact_force_abs(),
        c.contact_torque_abs(),
    ];
    extend(&mut out, forces);
    out.push(c.contact_penetration());
    if let (Some(k), Some(r), Some(block)) = (c.jacobian_k(), c.jacobian_r(), c.jacobian_krm()) {
        out.extend(k);
        out.extend(r);
        out.extend(block.matrix);
    }
    out
}

fn write_reports(
    visit: impl FnOnce(&mut dyn FnMut(&crate::physics::ReportedContact) -> bool),
    stop: usize,
) -> Vec<f64> {
    let mut out = Vec::new();
    let mut seen = 0;
    visit(&mut |r| {
        write_hit(&mut out, &r.hit);
        extend(&mut out, r.plane);
        extend(&mut out, [r.force, r.torque]);
        out.push(r.constraint_offset.into());
        seen += 1;
        seen != stop
    });
    out
}

/// Publish the numbers of `run` and return their count, or -1 with the buffer unchanged.
fn answer(run: impl FnOnce(&System, &[f64]) -> Option<Vec<f64>>) -> i32 {
    let out = WORLD.with_borrow(|world| DATA.with_borrow(|d| run(world, d)));
    let Some(out) = out else {
        return -1;
    };
    let n = out.len() as i32;
    DATA.replace(out);
    n
}

/// A new object, from the values buffer: `kind` 0 a ChContactNSC or ChContactNSCrolling from a hit, a composite and
/// optionally the 3 cached reactions; 1 a ChContactSMC from the step, a hit and a composite; 2 a contact container for
/// the contact method of the world, from no values. Returns its handle, or -1 for values that are refused and beyond 256
/// objects.
#[no_mangle]
pub extern "C" fn contact_object_new(kind: u32) -> i32 {
    let object = WORLD.with_borrow(|world| {
        DATA.with_borrow(|d| {
            Some(match kind {
                0 => {
                    let (hit, m, cache) = nsc_input(d)?;
                    Object::Nsc(NscContact::new(world, hit, &m, cache).ok()?)
                }
                1 => {
                    let (step, hit, m) = smc_input(d)?;
                    Object::Smc(SmcContact::new(world, step, hit, &m).ok()?)
                }
                2 if d.is_empty() => Object::List(ContactContainer::new(world)?),
                _ => return None,
            })
        })
    });
    let Some(object) = object else {
        return -1;
    };
    OBJECTS.with_borrow_mut(|all| {
        if let Some(slot) = all.iter().position(Option::is_none) {
            all[slot] = Some(object);
            return slot as i32;
        }
        if all.len() >= MAX_OBJECTS {
            return -1;
        }
        all.push(Some(object));
        all.len() as i32 - 1
    })
}

type NscInput = (
    Hit,
    crate::physics::contact_material::CompositeNsc,
    Option<[f32; 3]>,
);

fn nsc_input(d: &[f64]) -> Option<NscInput> {
    let cache = match d.get(24..)? {
        [] => None,
        c => Some(<[f64; 3]>::try_from(c).ok()?.map(|v| v as f32)),
    };
    Some((read_hit(d)?, composite_nsc(&d[13..24])?, cache))
}

fn smc_input(d: &[f64]) -> Option<(f64, Hit, crate::physics::contact_material::CompositeSmc)> {
    let (&step, rest) = d.split_first()?;
    Some((step, read_hit(rest)?, composite_smc(rest.get(13..)?)?))
}

/// Drop an object. False for an unknown handle.
#[no_mangle]
pub extern "C" fn contact_object_free(handle: usize) -> bool {
    OBJECTS.with_borrow_mut(|all| {
        all.get_mut(handle)
            .is_some_and(|slot| slot.take().is_some())
    })
}

/// Call the same hook of a complementarity contact or a container.
macro_rules! hook {
    ($object:expr, $c:ident => $run:expr) => {
        match $object {
            Object::Nsc($c) => $run.ok()?,
            Object::List($c) => $run.ok()?,
            Object::Smc(_) => return None,
        }
    };
}

/// One operation of the object `handle`. Reads the values buffer, writes the result there and returns its length, or -1
/// with the object and the buffer unchanged. Operations of a complementarity contact and of a container:
/// 0 the state: for the contact see `write_nsc`, for a penalty contact `write_smc`, for a container the numbers of
///   contacts and of constraints;
/// 1 Reset of a contact from the values of `contact_object_new`;
/// 2 the compiled quirks, `index` 0 or 1;
/// 3 gather the reactions into the vector, from `index`; 4 scatter them; 5 the multipliers into the vector, from `index`;
/// 6 ContIntLoadResidual_CqL: the length of L, the factor, L and the residual, from `index`: the residual;
/// 7 ContIntLoadConstraint_C: the step, c, clamp (0 or 1), the recovery clamp and Qc, from `index`: Qc;
/// 8 ConstraintsBiLoad_C: the step, the factor, the recovery clamp and clamp; 9 ConstraintsBiReset;
/// 10 ContIntToDescriptor: L and then Qc, of one length, from `index`;
/// 11 ConstraintsFetch_react with the factor; 12 the rows that InjectConstraints appends;
/// 13 ContIntLoadResidual_F of a penalty contact or container: the factor and the residual;
/// 14 ContKRMmatricesLoad of these: the K and R factors.
///
/// Of a complementarity contact: 20 SetFriction, SetRollingFriction or SetSpinningFriction (`index` 0, 1, 2); 21 the
/// multipliers of its rows.
///
/// Of a penalty contact: 30 CalculateForceTorque: the step, the overlap, the normal and the speeds on A and B; 31
/// CalculateQ: the step, x and w of A, x and w of B; 32 CalculateJacobians: the step, giving K and R.
///
/// Of a container: 40 BeginAddContact, 41 EndAddContact, 42 RemoveAllContacts; 43 AddContact: the step, a hit and
/// nothing or two materials, giving 1, or 0 for a contact that is not added; 44 the reports of ReportAllContacts whose
/// callback returns false at the contact `index` (1 is the first, 0 never), 29 numbers each: the hit, the plane, the
/// force, the torque and the offset; 45 ComputeContactForces; 46 the force and torque of body `index`; 47 the state of
/// the contact `index`. Operation 48 returns the bodies and matrix of each KRM block.
/// Operation 49 supplies one external SMC sample as world force and direct torque on B.
#[no_mangle]
pub extern "C" fn contact_object(handle: usize, operation: u32, index: usize) -> i32 {
    OBJECTS.with_borrow_mut(|all| {
        let total: usize = all
            .iter()
            .flatten()
            .map(|o| match o {
                Object::List(c) => c.num_contacts(),
                _ => 0,
            })
            .sum();
        let Some(object) = all.get_mut(handle).and_then(Option::as_mut) else {
            return -1;
        };
        answer(|world, d| {
            if d.len() > MAX_VECTOR {
                return None;
            }
            run(world, object, operation, index, d, total)
        })
    })
}

/// Run `f` on the contact container `handle` and the world. None for a handle of another object.
pub(super) fn with_container<T>(
    handle: usize,
    f: impl FnOnce(&mut ContactContainer, &mut System) -> Option<T>,
) -> Option<T> {
    OBJECTS.with_borrow_mut(|all| match all.get_mut(handle)?.as_mut()? {
        Object::List(container) => WORLD.with_borrow_mut(|world| f(container, world)),
        _ => None,
    })
}

fn flag(v: f64) -> Option<bool> {
    (v == 0. || v == 1.).then_some(v == 1.)
}

fn run(
    world: &System,
    object: &mut Object,
    operation: u32,
    index: usize,
    d: &[f64],
    total: usize,
) -> Option<Vec<f64>> {
    let mut out = Vec::new();
    match operation {
        0 => match object {
            Object::Nsc(c) => out = write_nsc(c),
            Object::Smc(c) => out = write_smc(c),
            Object::List(c) => out.extend([
                c.num_contacts() as f64,
                c.num_constraints_unilateral() as f64,
            ]),
        },
        1 => match object {
            Object::Nsc(c) => {
                let (hit, m, cache) = nsc_input(d)?;
                c.reset(world, hit, &m, cache).ok()?;
            }
            Object::Smc(c) => {
                let (step, hit, m) = smc_input(d)?;
                c.reset(world, step, hit, &m).ok()?;
            }
            Object::List(_) => return None,
        },
        2 => {
            let on = (index <= 1).then_some(index == 1)?;
            match object {
                Object::Nsc(c) => c.set_compiled_quirks(on),
                Object::Smc(c) => c.set_compiled_quirks(on),
                Object::List(c) => c.set_compiled_quirks(on),
            }
        }
        3 => {
            out = d.to_vec();
            hook!(object, c => c.gather_reactions(index, &mut out));
        }
        4 => hook!(object, c => c.scatter_reactions(index, d)),
        5 => {
            out = d.to_vec();
            hook!(object, c => c.from_descriptor(index, &mut out));
        }
        6 => {
            let [n, factor, rest @ ..] = d else {
                return None;
            };
            let (l, r) = rest.split_at_checked(body(*n)?)?;
            out = r.to_vec();
            hook!(object, c => c.load_residual_cql(index, &mut out, l, *factor));
        }
        7 => {
            let [step, c, clamp, limit, qc @ ..] = d else {
                return None;
            };
            let clamp = flag(*clamp)?;
            out = qc.to_vec();
            hook!(object, o => o.load_constraint_c(world, *step, index, &mut out, *c, clamp, *limit));
        }
        8 => {
            let &[step, factor, limit, clamp] = d else {
                return None;
            };
            let clamp = flag(clamp)?;
            hook!(object, c => c.bi_load_c(world, step, factor, limit, clamp));
        }
        9 => match object {
            Object::Nsc(c) => c.bi_reset(),
            Object::List(c) => c.bi_reset(),
            Object::Smc(_) => return None,
        },
        10 => {
            let (l, qc) = d.len().is_multiple_of(2).then(|| d.split_at(d.len() / 2))?;
            hook!(object, c => c.to_descriptor(index, l, qc));
        }
        11 => {
            let &[factor] = d else {
                return None;
            };
            hook!(object, c => c.fetch_react(factor));
        }
        12 => {
            let mut descriptor = SystemDescriptor::default();
            let mut insertion = descriptor.begin_insertion();
            match object {
                Object::Nsc(c) => {
                    c.inject_constraints(&mut insertion);
                }
                Object::List(c) => c.inject_constraints(&mut insertion),
                Object::Smc(_) => return None,
            }
            write_rows(&mut out, insertion.constraints_mut());
        }
        13 => {
            let (&factor, r) = d.split_first()?;
            out = r.to_vec();
            match object {
                Object::Smc(c) => c.load_residual_f(world, &mut out, factor).ok()?,
                Object::List(c) => c.load_residual_f(world, &mut out, factor).ok()?,
                Object::Nsc(_) => return None,
            }
        }
        14 => {
            let &[k, r] = d else {
                return None;
            };
            match object {
                Object::Smc(c) => c.load_krm(k, r).ok()?,
                Object::List(c) => c.load_krm(k, r).ok()?,
                Object::Nsc(_) => return None,
            }
        }
        20 | 21 => {
            let Object::Nsc(c) = object else {
                return None;
            };
            let done = match (operation, index, d) {
                (20, 0, &[v]) => c.set_friction(v),
                (20, 1, &[v]) => c.set_rolling_friction(v as f32),
                (20, 2, &[v]) => c.set_spinning_friction(v as f32),
                (21, _, l) => c.set_multipliers(l).is_ok(),
                _ => false,
            };
            done.then_some(())?;
        }
        30..=32 => {
            let Object::Smc(c) = object else {
                return None;
            };
            let (&step, rest) = d.split_first()?;
            match (operation, rest.len()) {
                (30, 10) => {
                    let speeds = [vec3(&rest[4..]), vec3(&rest[7..])];
                    let normal = vec3(&rest[1..]);
                    let wrench = c.calculate_force_torque(world, step, rest[0], normal, speeds);
                    let (force, torque) = wrench.ok()?;
                    extend(&mut out, [force, torque]);
                }
                (31, 26) => {
                    let (x, w) = ([&rest[..7], &rest[13..20]], [&rest[7..13], &rest[20..]]);
                    out.extend(c.calculate_q(world, step, x, w).ok()?);
                }
                (32, 0) => {
                    let j = c.calculate_jacobians(world, step).ok()?;
                    out.extend(j.k);
                    out.extend(j.r);
                }
                _ => return None,
            }
        }
        40..=49 => {
            let Object::List(c) = object else {
                return None;
            };
            match operation {
                40 => c.begin_add_contact(),
                41 => c.end_add_contact(),
                42 => c.remove_all_contacts(),
                43 => {
                    let (&step, rest) = d.split_first()?;
                    let hit = read_hit(rest)?;
                    let materials = read_materials(c.method(), &rest[13..])?;
                    if total >= MAX_CONTACTS {
                        return None;
                    }
                    let added = c.add_contact(world, step, hit, materials).ok()?;
                    out.push(f64::from(u8::from(added)));
                }
                49 => {
                    if d.len() != 6 || !c.set_smc_wrench(index, vec3(d), vec3(&d[3..])) {
                        return None;
                    }
                }
                44 => out = write_reports(|f| c.report_all_contacts(f), index),
                45 => c.compute_contact_forces(world).ok()?,
                46 => {
                    world.contactable(index)?;
                    extend(
                        &mut out,
                        [c.contactable_force(index), c.contactable_torque(index)],
                    );
                }
                47 => {
                    out = match c.nsc_contact_mut(index) {
                        Some(contact) => write_nsc(contact),
                        None => write_smc(c.smc_contact_mut(index)?),
                    };
                }
                _ => {
                    let mut descriptor = SystemDescriptor::default();
                    let mut insertion = descriptor.begin_insertion();
                    c.inject_krm(&mut insertion);
                    for block in insertion.blocks_mut() {
                        out.extend(block.variables.iter().map(|&v| v as f64));
                        out.extend(&block.matrix);
                    }
                }
            }
        }
        _ => return None,
    }
    Some(out)
}

/// The contacts that the AddContact callback of the next step will see (`System::contact_candidates`): for each the hit
/// (13) and its composite material before the callback (11 or 13). Returns the number of values, or -1.
#[no_mangle]
pub extern "C" fn contact_candidates() -> i32 {
    let out = WORLD.with_borrow_mut(|world| {
        let candidates = world.contact_candidates().ok()?;
        let mut out = Vec::new();
        for (hit, composite) in &candidates {
            write_hit(&mut out, hit);
            match composite {
                Composite::Nsc(m) => out.extend(m.values().map(f64::from)),
                Composite::Smc(m) => out.extend(m.values().map(f64::from)),
            }
        }
        Some(out)
    });
    let Some(out) = out else {
        return -1;
    };
    let n = out.len() as i32;
    DATA.replace(out);
    n
}

/// The composite material that the callback of AddContact would see for the hit of the values buffer: the number of
/// values (11 or 13), 0 for a contact that a container leaves out (two inactive bodies, or no overlap in SMC), or -1.
#[no_mangle]
pub extern "C" fn contact_composite() -> i32 {
    answer(|world, d| {
        let hit = (d.len() == 13).then(|| read_hit(d))??;
        let active = hit.contactables(world).ok()?.map(|c| c.is_contact_active());
        let composite = world.composite(&hit, None)?;
        if active == [false; 2] {
            return Some(Vec::new());
        }
        Some(match composite {
            Composite::Nsc(m) => m.values().map(f64::from).to_vec(),
            Composite::Smc(_) if hit.contact.depth >= 0. => Vec::new(),
            Composite::Smc(m) => m.values().map(f64::from).to_vec(),
        })
    })
}

/// RegisterAddContactCallback for the next step: a callback that gives each contact the composite material of the
/// values buffer, which holds the records of [contact_candidates]. The step fails when it has a contact without a
/// record. False, with the callback unchanged, for another layout or the linear penalty law.
#[no_mangle]
pub extern "C" fn contact_set_composites() -> bool {
    WORLD.with_borrow_mut(|world| {
        let Some(method) = world.contact_method() else {
            return false;
        };
        let records = DATA.with_borrow(|d| {
            let rows = d.chunks_exact(13 + composite_width(method));
            rows.remainder().is_empty().then_some(())?;
            rows.map(|row| Some((read_hit(row)?, read_composite(method, &row[13..])?)))
                .collect::<Option<Vec<_>>>()
        });
        let Some(records) = records else {
            return false;
        };
        let next = AtomicUsize::new(0);
        let callback = AddContactCallback::new(move |hit: &Hit, composite: &mut Composite| {
            // The step can drop contacts of the list, but keeps their order.
            let from = next.load(Ordering::Relaxed).min(records.len());
            match records[from..].iter().position(|(known, _)| known == hit) {
                Some(k) => {
                    *composite = records[from + k].1;
                    next.store(from + k + 1, Ordering::Relaxed);
                }
                None => match composite {
                    Composite::Nsc(m) => m.static_friction = f32::NAN,
                    Composite::Smc(m) => m.mu_eff = f32::NAN,
                },
            }
        });
        world.register_add_contact_callback(Some(callback));
        true
    })
}

/// Remove the callback of [contact_set_composites]. Returns whether there was one.
#[no_mangle]
pub extern "C" fn contact_clear_callback() -> bool {
    WORLD.with_borrow_mut(|world| {
        let set = world.add_contact_callback().is_some();
        world.register_add_contact_callback(None);
        set
    })
}

/// AddContact for the next step, from the values buffer: a hit and nothing or two materials. False when it is refused.
#[no_mangle]
pub extern "C" fn contact_add() -> bool {
    WORLD.with_borrow_mut(|world| {
        let read = DATA.with_borrow(|d| {
            let hit = read_hit(d)?;
            let materials = match world.contact_method() {
                Some(method) => read_materials(method, &d[13..])?,
                None if d.len() == 13 => None,
                None => return None,
            };
            Some((hit, materials))
        });
        read.is_some_and(|(hit, materials)| world.add_contact(hit, materials))
    })
}

/// ChSystemSMC::SetContactStiff. False for a value other than 0 or 1.
#[no_mangle]
pub extern "C" fn contact_set_stiff(stiff: u32) -> bool {
    if stiff <= 1 {
        WORLD.with_borrow_mut(|world| world.set_contact_stiff(stiff == 1));
    }
    stiff <= 1
}

/// ChSystemSMC::IsContactStiff, 0 or 1.
#[no_mangle]
pub extern "C" fn contact_is_stiff() -> u32 {
    WORLD.with_borrow(|world| world.contact_stiff().into())
}

/// ReportAllContacts of the last accepted step, with the 29 numbers per contact of operation 44 of [contact_object] and
/// `first_row` constraint rows before the first contact. Returns the number of values.
#[no_mangle]
pub extern "C" fn contact_report_all(first_row: u32) -> i32 {
    answer(|world, _| {
        let first = i32::try_from(first_row).ok()?;
        first.checked_add(1 << 24)?;
        Some(write_reports(
            |f| world.report_all_contacts(first as usize, f),
            0,
        ))
    })
}
