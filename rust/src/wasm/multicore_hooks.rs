//! What the two multicore systems of [`super::multicore_system`] share
//! beyond their step: settings, measures, the mass matrix, the contact
//! hooks and the matrix helpers of ChConstraintUtils.h. `smooth` picks the
//! smooth-contact system. Inputs and outputs pass through DATA.
use super::geometry::DATA;
use super::multicore_system::{code, nsc_material, put, smc_material, KINDS, SMC, SYSTEM};
use crate::collision::system::RigidContact;
use crate::loads::Modulation;
use crate::math::{Quat, Vec3};
use crate::multicore_contact::constraint_utils::{compute_jacobian_rolling, ConstraintMatrix};
use crate::multicore_contact::contacts::{AddContactCallback, AddedContact};
use crate::multicore_contact::loads::ShaftLoad;
use crate::multicore_contact::settings::{MeasuresContainer, Settings};
use crate::multicore_contact::shafts::{MAX_CURVE_POINTS, MAX_SHAFTS};
use crate::multicore_contact::smc::{AdhesionModel, Displacement, ForceModel};
use crate::multicore_contact::Mode;
use crate::physics::contact_material::{CombineLaw, CompositeNsc, CompositeSmc, CompositionLaws};
use crate::shaft::{converter::Converter, engine::Engine};
use std::cell::RefCell;

/// Values of one contact of [`multicore_system_candidates`] before its
/// composite material, of the composite of each system and of one record of
/// [`multicore_system_add_contact`] before its materials.
const CONTACT: usize = 15;
const NSC_COMPOSITE: usize = 11;
const SMC_COMPOSITE: usize = 13;
/// Values of a material record of each system.
const NSC_MATERIAL: usize = 8;
const SMC_MATERIAL: usize = 13;

thread_local! {
    // The composites that the callback of the next step hands out in order,
    // and the next one.
    static COMPOSITES: RefCell<(Vec<f64>, usize)> = const { RefCell::new((Vec::new(), 0)) };
    static MATRIX: RefCell<Option<ConstraintMatrix>> = const { RefCell::new(None) };
}

// Run an expression that gives an Option on the chosen system.
macro_rules! on_system {
    ($smooth:expr, $sys:ident => $body:expr) => {
        if $smooth {
            SMC.with_borrow_mut(|slot| {
                let $sys = slot.as_mut()?;
                $body
            })
        } else {
            SYSTEM.with_borrow_mut(|slot| {
                let $sys = slot.as_mut()?;
                $body
            })
        }
    };
}

fn mode(m: Mode) -> f64 {
    match m {
        Mode::Normal => 0.,
        Mode::Sliding => 1.,
        Mode::Spinning => 2.,
    }
}

fn settings(s: &Settings) -> Vec<f64> {
    let c = &s.solver;
    let flag = |b: bool| f64::from(u8::from(b));
    let kind = KINDS.iter().position(|k| *k == c.solver_type);
    let model = match c.smc.model {
        ForceModel::Hooke => 0.,
        ForceModel::Hertz => 1.,
        ForceModel::PlainCoulomb => 2.,
        ForceModel::Flores => 3.,
    };
    let adhesion = match c.smc.adhesion {
        AdhesionModel::Constant => 0.,
        AdhesionModel::Dmt => 1.,
        AdhesionModel::Perko => 2.,
    };
    let displacement = match c.smc.displacement {
        Displacement::None => 0.,
        Displacement::OneStep => 1.,
        Displacement::MultiStep => 2.,
    };
    let mut out = vec![
        c.tolerance,
        c.tol_speed,
        c.tolerance_objective,
        flag(c.update_rhs),
        flag(c.test_objective),
        c.alpha,
        c.contact_recovery_speed,
        c.bilateral_clamp_speed,
        flag(c.clamp_bilaterals),
        flag(c.compute_n),
        flag(c.use_full_inertia_tensor),
        f64::from(c.max_iteration),
        f64::from(c.max_iteration_normal),
        f64::from(c.max_iteration_sliding),
        f64::from(c.max_iteration_spinning),
        f64::from(c.max_iteration_bilateral),
        kind.map_or(-1., |k| k as f64),
        mode(c.solver_mode),
        mode(c.local_solver_mode),
        model,
        adhesion,
        displacement,
        flag(c.smc.use_material_properties),
        c.smc.characteristic_velocity,
        c.smc.min_slip_velocity,
        c.smc.min_roll_velocity,
        c.smc.min_spin_velocity,
        flag(c.cache_step_length),
        flag(c.precondition),
        flag(c.use_power_iteration),
        f64::from(c.max_power_iteration),
        c.power_iter_tolerance,
        f64::from(c.skip_residual),
        s.step_size,
    ];
    out.extend(s.gravity);
    out
}

/// `GetSettings` ([`Settings`]): DATA receives 37 values, the solver
/// settings in the order of ChSettings.h (`tolerance` to `skip_residual`,
/// flags 0 or 1, enumerations with the codes of the configure exports), the
/// step size and the gravity (3); returns 37, or -1 without a system.
#[no_mangle]
pub extern "C" fn multicore_system_settings(smooth: bool) -> i32 {
    on_system!(smooth, sys => Some(put(settings(&sys.settings())))).unwrap_or(-1)
}

fn measures(m: &MeasuresContainer, residual: f64) -> Vec<f64> {
    let c = &m.collision;
    let mut out = Vec::new();
    for v in [
        c.min_bounding_point,
        c.max_bounding_point,
        c.global_origin,
        c.bin_size,
        c.inv_bin_size,
        c.rigid_min_bounding_point,
        c.rigid_max_bounding_point,
        c.part_min_bounding_point,
        c.part_max_bounding_point,
    ] {
        out.extend([v.x, v.y, v.z]);
    }
    out.extend(c.part_bins_per_axis.map(|b| b as f64));
    let s = &m.solver;
    out.extend([
        c.number_of_bins_active as f64,
        c.number_of_bin_intersections as f64,
        c.number_of_contacts_possible as f64,
        f64::from(s.total_iteration),
        s.residual,
        s.objective_value,
        s.old_objective_value,
        s.bilateral_apgd_step_length,
        s.normal_apgd_step_length,
        s.sliding_apgd_step_length,
        s.spinning_apgd_step_length,
        s.lambda_max,
        residual,
    ]);
    out.extend(&s.maxd_hist);
    out.extend(&s.maxdeltalambda_hist);
    out
}

/// `measures` of the last step ([`MeasuresContainer`]): DATA receives nine
/// points of three values (the grid minimum, maximum and origin, the bin
/// size and its inverse, the bounds of the shapes, the bounds of the
/// particles), the particle bins per axis (3), the active bins, the bin
/// intersections, the possible contacts, the iteration total, residual,
/// objective, old objective, the bilateral, normal, sliding and spinning
/// step lengths, `lambda_max` and `GetResidual`, then the history of the
/// residual and that of the objective, equally long; returns the DATA
/// length, or -1 without a system.
#[no_mangle]
pub extern "C" fn multicore_system_measures(smooth: bool) -> i32 {
    on_system!(smooth, sys => Some(put(measures(sys.measures(), sys.solver_residual()))))
        .unwrap_or(-1)
}

/// `ComputeMassMatrix`: DATA receives (row, column, value) of every stored
/// entry, at most 217088 for the largest system; returns the DATA length, or
/// -1 without a system.
#[no_mangle]
pub extern "C" fn multicore_system_mass_matrix(smooth: bool) -> i32 {
    on_system!(smooth, sys => {
        let m = sys.mass_matrix();
        let mut out = Vec::new();
        out.try_reserve_exact(3 * m.len()).ok()?;
        out.extend(m.iter().flat_map(|&(r, c, v)| [r as f64, c as f64, v]));
        Some(put(out))
    })
    .unwrap_or(-1)
}

/// `GetBodyAppliedForce` and `GetBodyAppliedTorque` of the last step: DATA
/// receives six values per body; returns the DATA length, or -1 without a
/// system.
#[no_mangle]
pub extern "C" fn multicore_system_applied_forces(smooth: bool) -> i32 {
    on_system!(smooth, sys => Some(put(sys.applied_forces()))).unwrap_or(-1)
}

/// `CalculateConstraintViolation`: DATA receives one value per bilateral
/// row of the last step; returns the DATA length, or -1 without a system.
#[no_mangle]
pub extern "C" fn multicore_system_constraint_violation(smooth: bool) -> i32 {
    on_system!(smooth, sys => Some(put(sys.constraint_violation().to_vec()))).unwrap_or(-1)
}

/// `GetNumContacts` of the NSC system, the particle contacts included; -1
/// without a system.
#[no_mangle]
pub extern "C" fn multicore_nsc_contact_count() -> i32 {
    SYSTEM.with_borrow(|slot| slot.as_ref().map_or(-1, |sys| sys.contact_count() as i32))
}

/// `ct_body_map` of the smooth-contact system: DATA receives one value per
/// body of the last step, its index among the bodies in contact or -1;
/// returns the DATA length, or -1 without a system.
#[no_mangle]
pub extern "C" fn multicore_smc_system_contact_map() -> i32 {
    SMC.with_borrow(|slot| {
        let map = slot.as_ref()?.contact_forces_map();
        let out = map.iter().map(|i| i.map_or(-1., |i| i as f64)).collect();
        Some(put(out))
    })
    .unwrap_or(-1)
}

/// `SolveSystem` of the NSC system
/// ([`crate::multicore_contact::system::SystemNsc::solve_system`]): DATA
/// receives the contact count, iterations and residual, then the velocity of
/// every column; returns the DATA length, or -1 with nothing changed.
#[no_mangle]
pub extern "C" fn multicore_nsc_solve_system(dt: f64) -> i32 {
    SYSTEM
        .with_borrow_mut(|slot| {
            let sys = slot.as_mut()?;
            let r = sys.solve_system(dt)?;
            let mut out = vec![r.contacts as f64, r.iterations as f64, r.residual];
            out.extend(sys.velocities());
            Some(put(out))
        })
        .unwrap_or(-1)
}

/// `AssembleSystem` of the NSC system
/// ([`crate::multicore_contact::system::SystemNsc::assemble_system`]): DATA
/// receives the counts of rows, velocity columns and entries of D^T, the
/// entries (row, column, value), the right-hand side of every row, then the
/// speed and the force of every column; returns the DATA length, or -1.
#[no_mangle]
pub extern "C" fn multicore_nsc_assemble_system(dt: f64, max_recovery_speed: f64) -> i32 {
    SYSTEM
        .with_borrow(|slot| {
            let a = slot.as_ref()?.assemble_system(dt, max_recovery_speed)?;
            let entries = a.rows.d_t();
            let bias = a.rows.bias();
            let n = a.velocity.len();
            let mut out = Vec::new();
            out.try_reserve_exact(3 + 3 * entries.len() + bias.len() + 2 * n)
                .ok()?;
            out.extend([bias.len() as f64, n as f64, entries.len() as f64]);
            for (r, c, v) in entries {
                out.extend([r as f64, c as f64, v]);
            }
            out.extend_from_slice(bias);
            out.extend(a.velocity);
            out.extend(a.force);
            Some(put(out))
        })
        .unwrap_or(-1)
}

/// `Dx` of the impulses of the last step (six values per body), then
/// `D_Tx` of its velocities (the normal and sliding rows of the contacts):
/// DATA receives both; returns the DATA length, or -1 without a system or a
/// step.
#[no_mangle]
pub extern "C" fn multicore_nsc_contact_products() -> i32 {
    SYSTEM
        .with_borrow(|slot| {
            let sys = slot.as_ref()?;
            let rows = sys.last_rows()?;
            let mut out = rows.dx(sys.impulses())?;
            out.extend(rows.d_tx(sys.velocities())?);
            Some(put(out))
        })
        .unwrap_or(-1)
}

/// `SetMaterialCompositionStrategy` with one law per coefficient group
/// ([`CompositionLaws`]): DATA holds eight codes, 0 min, 1 max, 2 sum, 3
/// mean, for friction, cohesion, restitution, damping, compliance, adhesion
/// multiplier, stiffness and damping coefficient. False, with the laws
/// unchanged, without a system or for another DATA length or code.
#[no_mangle]
pub extern "C" fn multicore_system_set_composition(smooth: bool) -> bool {
    let laws = DATA.with_borrow(|d| {
        let codes: [f64; 8] = d[..].try_into().ok()?;
        let laws: Vec<CombineLaw> = codes
            .into_iter()
            .map(CombineLaw::from_code)
            .collect::<Option<_>>()?;
        Some(CompositionLaws(laws.try_into().ok()?))
    });
    let Some(laws) = laws else {
        return false;
    };
    on_system!(smooth, sys => {
        sys.set_material_composition_strategy(laws);
        Some(())
    })
    .is_some()
}

fn contact(c: &RigidContact, shift: Option<[Vec3; 2]>) -> [f64; CONTACT] {
    let [sa, sb] = shift.unwrap_or([Vec3::ZERO; 2]);
    let (n, a, b) = (c.normal, c.point_a + sa, c.point_b + sb);
    [
        c.bodies.0 as f64,
        c.bodies.1 as f64,
        c.shapes.0 as f64,
        c.shapes.1 as f64,
        n.x,
        n.y,
        n.z,
        a.x,
        a.y,
        a.z,
        b.x,
        b.y,
        b.z,
        c.depth,
        c.effective_radius,
    ]
}

/// The contacts of the next step before its callback (`candidate_contacts`):
/// DATA receives per contact the bodies (2), the shapes (2), the normal, the
/// points on both (3 each, as the callback receives them), the distance and
/// the effective radius, then the composite material (11 values of
/// `ChContactMaterialCompositeNSC` or 13 of `ChContactMaterialCompositeSMC`
/// in declaration order); returns the DATA length, or -1 without a system or
/// when a step refuses its collision passes.
#[no_mangle]
pub extern "C" fn multicore_system_candidates(smooth: bool) -> i32 {
    on_system!(smooth, sys => {
        let list = sys.candidate_contacts()?;
        let width = CONTACT + if smooth { SMC_COMPOSITE } else { NSC_COMPOSITE };
        let mut out = Vec::new();
        out.try_reserve_exact(width * list.len()).ok()?;
        for (c, m) in &list {
            let at = |b: usize| sys.bodies()[b].position();
            let shift = sys
                .compiled_quirks()
                .then(|| [at(c.bodies.0), at(c.bodies.1)]);
            out.extend(contact(c, shift));
            out.extend(m.values().map(f64::from));
        }
        Some(put(out))
    })
    .unwrap_or(-1)
}

// The next composite; NaN once they run out, which the step refuses.
fn next_composite<const N: usize>() -> [f32; N] {
    COMPOSITES.with_borrow_mut(|(values, next)| {
        let from = *next * N;
        *next += 1;
        let record = values.get(from..from + N);
        std::array::from_fn(|i| record.map_or(f32::NAN, |r| r[i] as f32))
    })
}

/// `RegisterAddContactCallback` for the next steps: a callback that gives
/// the contacts of the collision system, in order, the `count` composite
/// materials in DATA (see [`multicore_system_candidates`]). A step with
/// more contacts is refused, so the caller sends the composites before each
/// step. False, with the callback unchanged, without a system or for a DATA
/// length other than `count` records.
#[no_mangle]
pub extern "C" fn multicore_system_set_composites(smooth: bool, count: usize) -> bool {
    let width = if smooth { SMC_COMPOSITE } else { NSC_COMPOSITE };
    let Some(values) =
        DATA.with_borrow(|d| (Some(d.len()) == count.checked_mul(width)).then(|| d.clone()))
    else {
        return false;
    };
    let set = if smooth {
        let callback = AddContactCallback::new(|_, m: &mut CompositeSmc| {
            let [e, g, mu, roll, spin, cr, a, dmt, perko, kn, kt, gn, gt] = next_composite();
            *m = CompositeSmc {
                e_eff: e,
                g_eff: g,
                mu_eff: mu,
                mu_roll_eff: roll,
                mu_spin_eff: spin,
                cr_eff: cr,
                adhesion_eff: a,
                adhesion_mult_dmt_eff: dmt,
                adhesion_s_perko_eff: perko,
                kn,
                kt,
                gn,
                gt,
            };
        });
        SMC.with_borrow_mut(|slot| {
            slot.as_mut()
                .map(|sys| sys.register_add_contact_callback(Some(callback)))
        })
    } else {
        let callback = AddContactCallback::new(|_, m: &mut CompositeNsc| {
            let [fixed, slide, roll, spin, cr, c, damping, e, et, er, es] = next_composite();
            *m = CompositeNsc {
                static_friction: fixed,
                sliding_friction: slide,
                rolling_friction: roll,
                spinning_friction: spin,
                restitution: cr,
                cohesion: c,
                dampingf: damping,
                compliance: e,
                compliance_t: et,
                compliance_rolling: er,
                compliance_spinning: es,
            };
        });
        SYSTEM.with_borrow_mut(|slot| {
            slot.as_mut()
                .map(|sys| sys.register_add_contact_callback(Some(callback)))
        })
    };
    if set.is_some() {
        COMPOSITES.set((values, 0));
    }
    set.is_some()
}

/// Remove the callback of [`multicore_system_set_composites`]. Returns
/// whether one was set (`GetAddContactCallback`).
#[no_mangle]
pub extern "C" fn multicore_system_clear_callback(smooth: bool) -> bool {
    COMPOSITES.set((Vec::new(), 0));
    on_system!(smooth, sys => {
        let set = sys.add_contact_callback().is_some();
        sys.register_add_contact_callback(None);
        set.then_some(())
    })
    .is_some()
}

/// `AddContact` for the next step: DATA holds the bodies (2), the shapes
/// (2), the normal, the points on both (3 each), the distance and the
/// effective radius, then nothing for `AddContact(cinfo)` with the
/// materials of the shapes, or the material records of both bodies (8
/// values each for the NSC system, 13 for the smooth-contact system, as the
/// shape records). False, with nothing added, without a system, for another
/// DATA length or an invalid contact.
#[no_mangle]
pub extern "C" fn multicore_system_add_contact(smooth: bool) -> bool {
    DATA.with_borrow(|d| {
        let (c, materials) = d.split_at_checked(CONTACT)?;
        let index = |v: f64| code(v, 1 << 24);
        let v = |k: usize| Vec3::new(c[k], c[k + 1], c[k + 2]);
        let contact = RigidContact {
            bodies: (index(c[0])?, index(c[1])?),
            shapes: (index(c[2])?, index(c[3])?),
            normal: v(4),
            point_a: v(7),
            point_b: v(10),
            depth: c[13],
            effective_radius: c[14],
        };
        let width = if smooth { SMC_MATERIAL } else { NSC_MATERIAL };
        if !(materials.is_empty() || materials.len() == 2 * width) {
            return None;
        }
        let (a, b) = materials.split_at(materials.len() / 2);
        let given = !materials.is_empty();
        let added = if smooth {
            let materials = match given {
                true => Some((smc_material(a)?, smc_material(b)?)),
                false => None,
            };
            SMC.with_borrow_mut(|slot| {
                Some(
                    slot.as_mut()?
                        .add_contact(AddedContact { contact, materials }),
                )
            })
        } else {
            let materials = match given {
                true => Some((nsc_material(a)?, nsc_material(b)?)),
                false => None,
            };
            SYSTEM.with_borrow_mut(|slot| {
                Some(
                    slot.as_mut()?
                        .add_contact(AddedContact { contact, materials }),
                )
            })
        };
        added.filter(|ok| *ok)
    })
    .is_some()
}

/// Remove the contacts of [`multicore_system_add_contact`] that wait for the
/// next step (a refused step keeps them). False without a system.
#[no_mangle]
pub extern "C" fn multicore_system_clear_contacts(smooth: bool) -> bool {
    on_system!(smooth, sys => {
        sys.clear_added_contacts();
        Some(())
    })
    .is_some()
}

/// The grid of the broadphase (`broadphase_grid` of `collision_settings`) in
/// place of the fixed resolution of the configure exports: kind 0
/// `FIXED_BIN_SIZE` with the bin size (x, y, z) in m, 1 `FIXED_DENSITY` with
/// x shapes per bin. False, with the grid unchanged, without a system, for
/// another kind or a value that is not finite and positive.
#[no_mangle]
pub extern "C" fn multicore_system_set_grid(
    smooth: bool,
    kind: u32,
    x: f64,
    y: f64,
    z: f64,
) -> bool {
    on_system!(smooth, sys => match kind {
        0 => sys.collision_mut().set_grid_size(Vec3::new(x, y, z)),
        1 => sys.collision_mut().set_grid_density(x),
        _ => None,
    })
    .is_some()
}

/// `use_aabb_active` with `aabb_min` and `aabb_max` (DATA, 3 each, m): a
/// colliding body whose shapes all lie outside the box is not moved. False,
/// with nothing changed, without a system, for another DATA length or an
/// invalid box.
#[no_mangle]
pub extern "C" fn multicore_system_set_active_box(smooth: bool) -> bool {
    DATA.with_borrow(|d| {
        let &[ax, ay, az, bx, by, bz] = &d[..] else {
            return None;
        };
        let (min, max) = (Vec3::new(ax, ay, az), Vec3::new(bx, by, bz));
        on_system!(smooth, sys => sys.collision_mut().enable_active_box(min, max))
    })
    .is_some()
}

// The points (x, y) of one curve.
type Curve = Vec<[f64; 2]>;

// A shaft load from DATA by `kind` (see multicore_system_add_shaft_load).
fn shaft_load_record(kind: u32, first: usize, second: usize) -> Option<ShaftLoad> {
    let shaft = |v: f64| code(v, MAX_SHAFTS);
    if first > MAX_CURVE_POINTS || second > MAX_CURVE_POINTS {
        return None;
    }
    // The curves after `head` values.
    let curves = |d: &[f64], head: usize| -> Option<(Curve, Curve)> {
        if d.len() != head + 2 * (first + second) {
            return None;
        }
        let mut all: Curve = d[head..].as_chunks::<2>().0.to_vec();
        let rest = all.split_off(first);
        Some((all, rest))
    };
    DATA.with_borrow(|d| match (kind, &d[..]) {
        (0, &[a, b, law, p0, p1, p2, p3]) => Some(ShaftLoad::Torque {
            shafts: [shaft(a)?, shaft(b)?],
            torque: Modulation::unpack(law, [p0, p1, p2, p3])?,
        }),
        (1, &[a, b, stiffness, damping]) => Some(ShaftLoad::Spring {
            shafts: [shaft(a)?, shaft(b)?],
            stiffness,
            damping,
        }),
        (2, &[a, b, throttle, ..]) => {
            let (torque, losses) = curves(d, 3)?;
            Some(ShaftLoad::Engine(Engine {
                shafts: [shaft(a)?, shaft(b)?],
                torque,
                losses,
                throttle,
            }))
        }
        (3, &[a, b, c, ..]) => {
            let (capacity, torque_ratio) = curves(d, 3)?;
            Some(ShaftLoad::Converter(Converter {
                shafts: [shaft(a)?, shaft(b)?, shaft(c)?],
                capacity,
                torque_ratio,
            }))
        }
        _ => None,
    })
}

/// `Add` of an item that applies torques to shafts
/// (`SystemNsc::add_shaft_load`) of `kind`, DATA holding: 0
/// `ChShaftsMotorLoad` (shafts a, b, a modulation kind and its 4 values); 1
/// `ChShaftsTorsionSpring` (shafts a, b, stiffness, damping); 2
/// `ChShaftsThermalEngine` (shafts a, b, throttle, `first` points of the
/// torque curve, `second` points of a loss curve); 3
/// `ChShaftsTorqueConverter` (shafts a, b, c, `first` points of the capacity
/// factor, `second` points of the torque ratio), two values per point.
/// Returns the item index, or -1 with nothing added.
#[no_mangle]
pub extern "C" fn multicore_system_add_shaft_load(
    smooth: bool,
    kind: u32,
    first: usize,
    second: usize,
) -> i32 {
    on_system!(smooth, sys => sys.add_shaft_load(shaft_load_record(kind, first, second)?))
        .map_or(-1, |i| i as i32)
}

/// `Add` of a load to the `ChLoadContainer` of the system
/// (`SystemNsc::add_body_load`) from the record of `load_add` in
/// `load_buffer`. Returns its index, or -1 with nothing added.
#[no_mangle]
pub extern "C" fn multicore_system_add_body_load(smooth: bool) -> i32 {
    on_system!(smooth, sys => {
        let (mut load, compiled_quirks) = super::loads::buffered_load()?;
        if compiled_quirks {
            // ChLoadBodyBodyTorque keeps the rotation of the loaded body.
            load.compiled_frame = Some(sys.bodies().get(load.body)?.rotation());
        }
        sys.add_body_load(load)
    })
    .map_or(-1, |i| i as i32)
}

/// `SetNumThreads` of the collision system, empty in C++ and here. False
/// without a system.
#[no_mangle]
pub extern "C" fn multicore_system_set_num_threads(smooth: bool, threads: usize) -> bool {
    on_system!(smooth, sys => {
        sys.collision_mut().set_num_threads(threads);
        Some(())
    })
    .is_some()
}

/// `ReportProximities` of the collision system, which reports none: DATA
/// receives nothing; returns 0, or -1 without a system.
#[no_mangle]
pub extern "C" fn multicore_system_proximities(smooth: bool) -> i32 {
    on_system!(smooth, sys => {
        let list = sys.collision_mut().report_proximities();
        Some(put(list.iter().flat_map(|&(a, b)| [a as f64, b as f64]).collect()))
    })
    .unwrap_or(-1)
}

/// A new [`ConstraintMatrix`] of `rows` rows and `cols` columns, in place of
/// the earlier one.
#[no_mangle]
pub extern "C" fn multicore_matrix_create(rows: usize, cols: usize) {
    MATRIX.set(Some(ConstraintMatrix::new(rows, cols)));
}

/// One helper of ChConstraintUtils.h on the matrix at (`row`, `col`) with
/// the two vectors in DATA: 0 `AppendRow6` (the first value), 1
/// `AppendRow3` (the first value), 2 `SetRow6`, 3 `SetRow3`, 4
/// `AppendRow6Weak`, 5 `AppendRow3Weak`, 6 `SetRow3Weak`, 7 `SetCol3`, 8
/// `SetCol6`. False, with the matrix unchanged, without a matrix, for
/// another code or DATA length or a refused entry.
#[no_mangle]
pub extern "C" fn multicore_matrix_write(op: u32, row: usize, col: usize) -> bool {
    MATRIX.with_borrow_mut(|slot| {
        let Some(m) = slot.as_mut() else {
            return false;
        };
        DATA.with_borrow(|d| {
            let &[ax, ay, az, bx, by, bz] = &d[..] else {
                return false;
            };
            let (a, b) = (Vec3::new(ax, ay, az), Vec3::new(bx, by, bz));
            match op {
                0 => m.append_row6(row, col, ax),
                1 => m.append_row3(row, col, ax),
                2 => m.set_row6(row, col, a, b),
                3 => m.set_row3(row, col, a),
                4 => m.append_row6_weak(row, col, ax),
                5 => m.append_row3_weak(row, col, ax),
                6 => m.set_row3_weak(row, col, a),
                7 => m.set_col3(row, col, a),
                8 => m.set_col6(row, col, a, b),
                _ => false,
            }
        })
    })
}

/// The stored entries of the matrix: DATA receives (row, column, value) by
/// row, then column; returns the DATA length, or -1 without a matrix.
#[no_mangle]
pub extern "C" fn multicore_matrix_entries() -> i32 {
    MATRIX.with_borrow(|slot| {
        slot.as_ref().map_or(-1, |m| {
            let list = m.entries();
            put(list
                .iter()
                .flat_map(|&(r, c, v)| [r as f64, c as f64, v])
                .collect())
        })
    })
}

/// `Compute_Jacobian_Rolling`: DATA holds the orientation wxyz and the axes
/// U, V, W (3 each) and receives T1, T2, T3; returns 9, or -1 with DATA
/// unchanged for another length or a value that is not finite.
#[no_mangle]
pub extern "C" fn multicore_jacobian_rolling() -> i32 {
    DATA.with_borrow(|d| {
        let values: &[f64; 13] = d[..].try_into().ok()?;
        let q = Quat::new(values[0], values[1], values[2], values[3]);
        let v = |k: usize| Vec3::new(values[k], values[k + 1], values[k + 2]);
        compute_jacobian_rolling(q, [v(4), v(7), v(10)])
    })
    .map_or(-1, |t| {
        put(t.iter().flat_map(|v| [v.x, v.y, v.z]).collect())
    })
}
