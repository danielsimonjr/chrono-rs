use super::geometry::{index, DATA};
use crate::{
    math::Vec3,
    physics::{HertzMaterial, SmcMaterial},
    shell::{BendingModel, Mesh, Ply, SelfContact, ShellContact},
    shell_material::Material,
};
use std::cell::RefCell;

thread_local! {
    static PLIES:RefCell<Vec<Ply>>=const { RefCell::new(Vec::new()) };
    static GROUP: RefCell<Vec<Mesh>> = const { RefCell::new(Vec::new()) };
    static OTHER: RefCell<Mesh> = RefCell::new(Mesh::new(Vec3::ZERO));
    static MESH: RefCell<Mesh> = RefCell::new(Mesh::new(Vec3::ZERO));
}

/// Temporarily expose the second shell through the single-shell exports.
#[no_mangle]
pub extern "C" fn shell_swap() {
    MESH.with(|a| OTHER.with(|b| a.swap(b)));
}

#[no_mangle]
pub extern "C" fn shell_init(x: f64, y: f64, z: f64) -> bool {
    let g = Vec3::new(x, y, z);
    if !g.is_finite() {
        return false;
    }
    MESH.with(|m| m.replace(Mesh::new(g)));
    true
}
#[no_mangle]
pub extern "C" fn shell_set_collision_filter(family: u32, mask: u32) -> bool {
    let (Ok(family), Ok(mask)) = (u8::try_from(family), u16::try_from(mask)) else {
        return false;
    };
    MESH.with_borrow_mut(|mesh| mesh.set_collision_filter(family, mask).is_ok())
}

#[no_mangle]
pub extern "C" fn shell_collision_filter() -> u32 {
    let (family, mask) = MESH.with_borrow(Mesh::collision_filter);
    (u32::from(family) << 16) | u32::from(mask)
}

#[no_mangle]
pub extern "C" fn shell_node(x: f64, y: f64, z: f64, fixed: bool) -> i32 {
    MESH.with_borrow_mut(|m| {
        m.add_node(Vec3::new(x, y, z), fixed)
            .map_or(-1, |i| i as i32)
    })
}

#[no_mangle]
pub extern "C" fn shell_set_bending_model(model: u32) -> bool {
    let model = match model {
        0 => BendingModel::Exact,
        1 => BendingModel::Chrono,
        _ => return false,
    };
    MESH.with_borrow_mut(|m| m.set_bending_model(model));
    true
}

#[no_mangle]
pub extern "C" fn shell_set_velocity(i: usize, x: f64, y: f64, z: f64) -> bool {
    MESH.with_borrow_mut(|m| m.set_velocity(i, Vec3::new(x, y, z)).is_ok())
}

#[no_mangle]
pub extern "C" fn shell_ply(
    first: bool,
    rho: f64,
    h: f64,
    angle: f64,
    orthotropic: bool,
    ex: f64,
    ey: f64,
    nu: f64,
    g: f64,
) -> bool {
    let material = if orthotropic {
        Material::orthotropic(ex, ey, nu, g)
    } else {
        Material::isotropic(ex, nu)
    };
    let Ok(material) = material else { return false };
    PLIES.with_borrow_mut(|plies| {
        if first {
            plies.clear()
        }
        plies.push(Ply {
            material,
            density: rho,
            thickness: h,
            angle,
        });
    });
    true
}
#[no_mangle]
pub extern "C" fn shell_triangle(a: usize, b: usize, c: usize) -> i32 {
    PLIES.with_borrow(|plies| {
        MESH.with_borrow_mut(|m| m.add_laminate([a, b, c], plies).map_or(-1, |i| i as i32))
    })
}
#[no_mangle]
pub extern "C" fn shell_load(i: usize, x: f64, y: f64, z: f64) -> bool {
    MESH.with_borrow_mut(|m| m.set_load(i, Vec3::new(x, y, z)).is_ok())
}
#[no_mangle]
pub extern "C" fn shell_step(dt: f64) -> bool {
    MESH.with_borrow_mut(|m| m.step(dt).is_ok())
}

/// Return the number of self-contacts, or -1 if the step was rejected.
#[no_mangle]
pub extern "C" fn shell_step_with_self_contact(
    dt: f64,
    sweep_radius: f64,
    friction: f64,
    restitution: f64,
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion_law: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
    kn: f64,
    kt: f64,
    gn: f64,
    gt: f64,
    adhesion: f64,
    adhesion_dmt: f64,
    young: f64,
    poisson: f64,
) -> i32 {
    shell_evaluate_self_contact(
        false,
        dt,
        sweep_radius,
        friction,
        restitution,
        model,
        use_material_properties,
        one_step,
        adhesion_law,
        slip_threshold,
        impact_velocity,
        effective_radius,
        kn,
        kt,
        gn,
        gt,
        adhesion,
        adhesion_dmt,
        young,
        poisson,
    )
}

/// With report_only, return current contacts in DATA without stepping.
/// Each record stores A and B IDs, both xyz witnesses and the force on B.
#[no_mangle]
pub extern "C" fn shell_evaluate_self_contact(
    report_only: bool,
    dt: f64,
    sweep_radius: f64,
    friction: f64,
    restitution: f64,
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion_law: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
    kn: f64,
    kt: f64,
    gn: f64,
    gt: f64,
    adhesion: f64,
    adhesion_dmt: f64,
    young: f64,
    poisson: f64,
) -> i32 {
    shell_evaluate_contacts(
        false,
        0.,
        report_only,
        dt,
        sweep_radius,
        friction,
        restitution,
        model,
        use_material_properties,
        one_step,
        adhesion_law,
        slip_threshold,
        impact_velocity,
        effective_radius,
        kn,
        kt,
        gn,
        gt,
        adhesion,
        adhesion_dmt,
        young,
        poisson,
    )
}

#[no_mangle]
pub extern "C" fn shell_evaluate_contacts(
    paired: bool,
    other_radius: f64,
    report_only: bool,
    dt: f64,
    sweep_radius: f64,
    friction: f64,
    restitution: f64,
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion_law: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
    kn: f64,
    kt: f64,
    gn: f64,
    gt: f64,
    adhesion: f64,
    adhesion_dmt: f64,
    young: f64,
    poisson: f64,
) -> i32 {
    let Ok(Some(smc)) = super::assembly::decode_smc(
        model,
        use_material_properties,
        one_step,
        adhesion_law,
        slip_threshold,
        impact_velocity,
        effective_radius,
    ) else {
        return -1;
    };
    let settings = SelfContact {
        sweep_radius,
        friction,
        restitution,
        smc,
        coefficients: SmcMaterial {
            kn,
            kt,
            gn,
            gt,
            adhesion,
            adhesion_dmt,
        },
        elasticity: HertzMaterial { young, poisson },
    };
    let second = paired.then_some(SelfContact {
        sweep_radius: other_radius,
        ..settings
    });
    evaluate_contacts(report_only, dt, settings, second)
}

/// DATA holds two consecutive surface records. The SMC law belongs to the system.
#[no_mangle]
pub extern "C" fn shell_pair_materials(
    report_only: bool,
    dt: f64,
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion_law: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
) -> i32 {
    let Ok(Some(smc)) = super::assembly::decode_smc(
        model,
        use_material_properties,
        one_step,
        adhesion_law,
        slip_threshold,
        impact_velocity,
        effective_radius,
    ) else {
        return -1;
    };
    let Some((a, b)) = pair_materials(smc) else {
        return -1;
    };
    evaluate_contacts(report_only, dt, a, Some(b))
}

#[no_mangle]
pub extern "C" fn shell_step_combined(
    self_a: bool,
    self_b: bool,
    dt: f64,
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion_law: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
) -> i32 {
    let Ok(Some(smc)) = super::assembly::decode_smc(
        model,
        use_material_properties,
        one_step,
        adhesion_law,
        slip_threshold,
        impact_velocity,
        effective_radius,
    ) else {
        return -1;
    };
    let Some((a, b)) = pair_materials(smc) else {
        return -1;
    };
    MESH.with_borrow_mut(|mesh| {
        OTHER.with_borrow_mut(|other| {
            mesh.step_with_combined_contacts(other, dt, a, b, [self_a, self_b])
                .map_or(-1, |count| count as i32)
        })
    })
}

fn decode_surface(smc: crate::physics::Smc, row: &[f64; 11]) -> SelfContact {
    let &[sweep_radius, friction, restitution, kn, kt, gn, gt, adhesion, adhesion_dmt, young, poisson] =
        row;
    SelfContact {
        sweep_radius,
        friction,
        restitution,
        smc,
        coefficients: SmcMaterial {
            kn,
            kt,
            gn,
            gt,
            adhesion,
            adhesion_dmt,
        },
        elasticity: HertzMaterial { young, poisson },
    }
}

#[no_mangle]
pub extern "C" fn shell_group_init(count: usize) -> bool {
    if !(1..=Mesh::MAX_GROUP_SIZE).contains(&count) {
        return false;
    }
    GROUP.with_borrow_mut(|group| *group = vec![Mesh::default(); count]);
    true
}

#[no_mangle]
pub extern "C" fn shell_group_swap(id: usize) -> bool {
    GROUP.with_borrow_mut(|group| {
        let Some(slot) = group.get_mut(id) else {
            return false;
        };
        MESH.with_borrow_mut(|mesh| std::mem::swap(slot, mesh));
        true
    })
}

/// Each DATA record contains 11 surface properties and a self-contact flag.
#[no_mangle]
pub extern "C" fn shell_group_step(
    dt: f64,
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion_law: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
) -> i32 {
    shell_group_evaluate(
        false,
        dt,
        model,
        use_material_properties,
        one_step,
        adhesion_law,
        slip_threshold,
        impact_velocity,
        effective_radius,
    )
}

#[no_mangle]
pub extern "C" fn shell_group_evaluate(
    report: bool,
    dt: f64,
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion_law: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
) -> i32 {
    let Ok(Some(smc)) = super::assembly::decode_smc(
        model,
        use_material_properties,
        one_step,
        adhesion_law,
        slip_threshold,
        impact_velocity,
        effective_radius,
    ) else {
        return -1;
    };
    let action = if report {
        GroupAction::Report
    } else {
        GroupAction::Step
    };
    evaluate_group(action, dt, smc)
}

#[no_mangle]
pub extern "C" fn shell_group_step_with_spheres(
    dt: f64,
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion_law: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
) -> i32 {
    let Ok(Some(smc)) = super::assembly::decode_smc(
        model,
        use_material_properties,
        one_step,
        adhesion_law,
        slip_threshold,
        impact_velocity,
        effective_radius,
    ) else {
        return -1;
    };
    evaluate_group(GroupAction::StepWithSpheres, dt, smc)
}

#[no_mangle]
pub extern "C" fn shell_group_step_with_rigid_bodies(
    dt: f64,
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion_law: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
) -> i32 {
    let Ok(Some(smc)) = super::assembly::decode_smc(
        model,
        use_material_properties,
        one_step,
        adhesion_law,
        slip_threshold,
        impact_velocity,
        effective_radius,
    ) else {
        return -1;
    };
    evaluate_group(GroupAction::StepWithRigidBodies, dt, smc)
}

enum GroupAction {
    Report,
    Step,
    StepWithSpheres,
    StepWithRigidBodies,
}

fn evaluate_group(action: GroupAction, dt: f64, smc: crate::physics::Smc) -> i32 {
    GROUP.with_borrow_mut(|meshes| {
        DATA.with_borrow_mut(|data| {
            if data.len() != meshes.len() * 12 {
                return -1;
            }
            let mut settings = Vec::with_capacity(meshes.len());
            let mut flags = Vec::with_capacity(meshes.len());
            for row in data.as_chunks::<12>().0 {
                let (surface, tail) = row.split_first_chunk::<11>().unwrap();
                settings.push(decode_surface(smc, surface));
                flags.push(match tail[0] {
                    0. => false,
                    1. => true,
                    _ => return -1,
                });
            }
            match action {
                GroupAction::Step => {
                    return Mesh::step_group(meshes, dt, &settings, &flags).map_or(-1, |n| n as i32)
                }
                GroupAction::StepWithSpheres | GroupAction::StepWithRigidBodies => {
                    let step = if matches!(action, GroupAction::StepWithRigidBodies) {
                        Mesh::step_group_with_rigid_bodies
                    } else {
                        Mesh::step_group_with_spheres
                    };
                    return super::WORLD.with_borrow_mut(|world| {
                        step(meshes, world, dt, &settings, &flags).map_or(-1, |n| n as i32)
                    });
                }
                GroupAction::Report => {}
            }
            let Ok(hits) = Mesh::group_contacts(meshes, dt, &settings, &flags) else {
                return -1;
            };
            data.clear();
            for hit in &hits {
                data.extend(hit.meshes.map(|id| id as f64));
                write_contact(data, &hit.contact);
            }
            for hit in &hits {
                data.extend(contact_geometry(&hit.contact));
            }
            hits.len() as i32
        })
    })
}

fn pair_materials(smc: crate::physics::Smc) -> Option<(SelfContact, SelfContact)> {
    DATA.with_borrow(|data| {
        let ([a, b], []) = data.as_chunks::<11>() else {
            return None;
        };
        Some((decode_surface(smc, a), decode_surface(smc, b)))
    })
}

// Keep the original packed contact records at the front of DATA for
// older clients. A second block contains one geometry record per hit.
const GEOMETRY_WIDTH: usize = 5;

#[no_mangle]
pub extern "C" fn shell_contact_geometry_width() -> usize {
    GEOMETRY_WIDTH
}

fn contact_geometry(c: &ShellContact) -> [f64; GEOMETRY_WIDTH] {
    [
        c.normal.x,
        c.normal.y,
        c.normal.z,
        c.depth,
        c.effective_radius,
    ]
}

fn write_contact(data: &mut Vec<f64>, c: &ShellContact) {
    data.extend([c.faces[0] as f64, c.faces[1] as f64]);
    for v in [c.point_a, c.point_b, c.force] {
        data.extend([v.x, v.y, v.z]);
    }
}

fn evaluate_contacts(
    report_only: bool,
    dt: f64,
    settings: SelfContact,
    second: Option<SelfContact>,
) -> i32 {
    if report_only {
        let Ok(contacts) = MESH.with_borrow(|mesh| {
            if let Some(material) = second {
                OTHER.with_borrow(|other| {
                    mesh.contacts_with_materials(other, dt, settings, material)
                })
            } else {
                mesh.self_contacts(dt, settings)
            }
        }) else {
            return -1;
        };
        return DATA.with_borrow_mut(|data| {
            data.clear();
            for c in &contacts {
                write_contact(data, c);
            }
            for c in &contacts {
                data.extend(contact_geometry(c));
            }
            contacts.len() as i32
        });
    }
    MESH.with_borrow_mut(|mesh| {
        let result = if let Some(material) = second {
            OTHER.with_borrow_mut(|other| mesh.step_with_materials(other, dt, settings, material))
        } else {
            mesh.step_with_self_contact(dt, settings)
        };
        result.map_or(-1, |count| count as i32)
    })
}

#[no_mangle]
pub extern "C" fn shell_contact_velocity(face: usize, x: f64, y: f64, z: f64) -> usize {
    let point = Vec3::new(x, y, z);
    if !point.is_finite() {
        return 0;
    }
    let Ok(v) = MESH.with_borrow(|mesh| mesh.contact_velocity(face, point)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([v.x, v.y, v.z]);
        data.len()
    })
}

/// DATA contains one face ID, world point and world force per contact.
/// Decode the entire batch before applying transient forces.
#[no_mangle]
pub extern "C" fn shell_step_with_contacts(dt: f64) -> bool {
    if !dt.is_finite() || dt <= 0. {
        return false;
    }
    MESH.with_borrow_mut(|mesh| {
        let contacts = DATA.with_borrow(|data| {
            let (rows, tail) = data.as_chunks::<7>();
            if !tail.is_empty() || rows.len() > 65_536 {
                return None;
            }
            let mut contacts = Vec::new();
            contacts.try_reserve_exact(rows.len()).ok()?;
            for &[id, x, y, z, fx, fy, fz] in rows {
                let face = index(id)?;
                mesh.triangle_nodes(face)?;
                let point = Vec3::new(x, y, z);
                let force = Vec3::new(fx, fy, fz);
                if !point.is_finite() || !force.is_finite() {
                    return None;
                }
                contacts.push((face, point, force));
            }
            Some(contacts)
        });
        contacts.is_some_and(|rows| mesh.step_with_contacts(dt, &rows).is_ok())
    })
}

#[no_mangle]
pub extern "C" fn shell_time() -> f64 {
    MESH.with_borrow(Mesh::time)
}
#[no_mangle]
pub extern "C" fn shell_read_node(i: usize, j: usize) -> f64 {
    MESH.with_borrow(|m| {
        let Some(n) = m.node(i) else { return f64::NAN };
        let (p, v) = (n.position, n.velocity);
        [p.x, p.y, p.z, v.x, v.y, v.z, n.mass]
            .get(j)
            .copied()
            .unwrap_or(f64::NAN)
    })
}
#[no_mangle]
pub extern "C" fn shell_read_triangle(i: usize, j: usize) -> f64 {
    MESH.with_borrow(|m| {
        let Ok(t) = m.triangle_state(i) else {
            return f64::NAN;
        };
        let (n, e, k, f, b) = (t.normal, t.strain, t.curvature, t.force, t.moment);
        [
            t.area, n.x, n.y, n.z, e.x, e.y, e.z, k.x, k.y, k.z, f.x, f.y, f.z, b.x, b.y, b.z,
        ]
        .get(j)
        .copied()
        .unwrap_or(f64::NAN)
    })
}

use super::fluid::{adaptive_step, diagnostics, fixed_step, fluid_limits, reinitialize};
use crate::flex::Coupling;
thread_local! {
    static FLEX:RefCell<Coupling>=RefCell::new(Coupling::default());
}

#[no_mangle]
pub extern "C" fn flex_attach(id: usize, a: f64, b: f64, c: f64) -> i32 {
    MESH.with_borrow(|m| {
        FLEX.with_borrow_mut(|f| f.attach(m, id, [a, b, c]).map_or(-1, |i| i as i32))
    })
}

#[no_mangle]
pub extern "C" fn flex_step(dt: f64) -> bool {
    MESH.with_borrow_mut(|mesh| {
        fixed_step(|fluid| FLEX.with_borrow_mut(|c| c.step(fluid, mesh, dt)))
    })
}

#[no_mangle]
pub extern "C" fn flex_step_symplectic(dt: f64) -> bool {
    MESH.with_borrow_mut(|mesh| {
        fixed_step(|fluid| FLEX.with_borrow_mut(|c| c.step_symplectic(fluid, mesh, dt)))
    })
}

#[no_mangle]
pub extern "C" fn flex_reinitialize_density(method: u32) -> i32 {
    MESH.with_borrow(|mesh| {
        reinitialize(method, |fluid, method| {
            FLEX.with_borrow_mut(|c| c.reinitialize_density(fluid, mesh, method))
        })
    })
}

#[no_mangle]
pub extern "C" fn flex_diagnostics(spacing: f64, threshold: f64) -> i32 {
    MESH.with_borrow(|mesh| {
        diagnostics(|fluid| {
            FLEX.with_borrow_mut(|c| c.fluid_diagnostics(fluid, mesh, spacing, threshold))
        })
    })
}

#[no_mangle]
pub extern "C" fn flex_fluid_time_step_limits() -> usize {
    MESH.with_borrow(|mesh| {
        fluid_limits(|fluid| FLEX.with_borrow_mut(|c| c.fluid_time_step_limits(fluid, mesh)))
    })
}

#[no_mangle]
pub extern "C" fn flex_step_adaptive(max_dt: f64) -> f64 {
    MESH.with_borrow_mut(|mesh| {
        adaptive_step(|fluid| FLEX.with_borrow_mut(|c| c.step_adaptive(fluid, mesh, max_dt)))
    })
}

#[no_mangle]
pub extern "C" fn flex_step_symplectic_adaptive(max_dt: f64) -> f64 {
    MESH.with_borrow_mut(|mesh| {
        adaptive_step(|fluid| {
            FLEX.with_borrow_mut(|c| c.step_symplectic_adaptive(fluid, mesh, max_dt))
        })
    })
}

#[no_mangle]
pub extern "C" fn flex_load(id: usize, marker: bool, i: usize) -> f64 {
    FLEX.with_borrow(|c| {
        let v = if marker { c.force(id) } else { c.load(id) };
        v.and_then(|v| [v.x, v.y, v.z].get(i).copied())
            .unwrap_or(f64::NAN)
    })
}

/// The input buffer holds one shell surface. The rigid materials live on
/// their respective bodies. Output records are face, body, both witnesses,
/// normal, signed depth, geometric radius and force on the sphere.
#[no_mangle]
pub extern "C" fn shell_spheres(
    report: bool,
    dt: f64,
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion_law: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
    self_contact: bool,
) -> i32 {
    let Ok(Some(smc)) = super::assembly::decode_smc(
        model,
        use_material_properties,
        one_step,
        adhesion_law,
        slip_threshold,
        impact_velocity,
        effective_radius,
    ) else {
        return -1;
    };
    evaluate_rigid(report, dt, smc, self_contact, RigidShape::Sphere)
}

/// Report-only variant of shell_spheres for capsules. The group step
/// advances the world and all its shells together.
#[no_mangle]
pub extern "C" fn shell_capsules(
    report: bool,
    dt: f64,
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion_law: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
    self_contact: bool,
) -> i32 {
    let Ok(Some(smc)) = super::assembly::decode_smc(
        model,
        use_material_properties,
        one_step,
        adhesion_law,
        slip_threshold,
        impact_velocity,
        effective_radius,
    ) else {
        return -1;
    };
    evaluate_rigid(report, dt, smc, self_contact, RigidShape::Capsule)
}

/// As in shell_spheres, with body, shell face, rigid face before the
/// witness points. The force is applied to the rigid body.
#[no_mangle]
pub extern "C" fn shell_rigid_meshes(
    report: bool,
    dt: f64,
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion_law: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
    self_contact: bool,
) -> i32 {
    let Ok(Some(smc)) = super::assembly::decode_smc(
        model,
        use_material_properties,
        one_step,
        adhesion_law,
        slip_threshold,
        impact_velocity,
        effective_radius,
    ) else {
        return -1;
    };
    evaluate_rigid(report, dt, smc, self_contact, RigidShape::Mesh)
}

enum RigidShape {
    Sphere,
    Capsule,
    Mesh,
}

fn evaluate_rigid(
    report: bool,
    dt: f64,
    smc: crate::physics::Smc,
    self_contact: bool,
    shape: RigidShape,
) -> i32 {
    let Some(settings) =
        DATA.with_borrow(|data| Some(decode_surface(smc, data.as_slice().try_into().ok()?)))
    else {
        return -1;
    };
    if !report {
        return MESH.with_borrow_mut(|mesh| {
            super::WORLD.with_borrow_mut(|world| {
                match shape {
                    RigidShape::Mesh => {
                        mesh.step_with_rigid_meshes(world, dt, settings, self_contact)
                    }
                    RigidShape::Sphere if self_contact => {
                        mesh.step_with_spheres_and_self_contact(world, dt, settings)
                    }
                    RigidShape::Sphere => mesh.step_with_spheres(world, dt, settings),
                    RigidShape::Capsule => return -1,
                }
                .map_or(-1, |count| count as i32)
            })
        });
    }
    MESH.with_borrow(|mesh| {
        super::WORLD.with_borrow(|world| {
            DATA.with_borrow_mut(|data| {
                data.clear();
                if matches!(shape, RigidShape::Mesh) {
                    let Ok(hits) = mesh.rigid_mesh_contacts(world, dt, settings) else {
                        return -1;
                    };
                    for hit in &hits {
                        let c = &hit.contact;
                        data.push(hit.body as f64);
                        data.extend(c.faces.map(|id| id as f64));
                        write_rigid_contact(
                            data,
                            c.point_a,
                            c.point_b,
                            c.normal,
                            c.depth,
                            c.effective_radius,
                            c.force,
                        );
                    }
                    hits.len() as i32
                } else {
                    let query = if matches!(shape, RigidShape::Capsule) {
                        Mesh::capsule_contacts
                    } else {
                        Mesh::sphere_contacts
                    };
                    let Ok(hits) = query(mesh, world, dt, settings) else {
                        return -1;
                    };
                    for h in &hits {
                        data.extend([h.face as f64, h.body as f64]);
                        write_rigid_contact(
                            data,
                            h.point_a,
                            h.point_b,
                            h.normal,
                            h.depth,
                            h.effective_radius,
                            h.force,
                        );
                    }
                    hits.len() as i32
                }
            })
        })
    })
}

fn write_rigid_contact(
    data: &mut Vec<f64>,
    point_a: Vec3,
    point_b: Vec3,
    normal: Vec3,
    depth: f64,
    effective_radius: f64,
    force: Vec3,
) {
    for v in [point_a, point_b, normal] {
        data.extend([v.x, v.y, v.z]);
    }
    data.extend([depth, effective_radius, force.x, force.y, force.z]);
}
