//! One bond network per Wasm instance. All particle and bond data cross the
//! ABI in the shared f64 buffer. Negative results indicate failure.
mod container;
mod fill;
mod materials;
mod view;
use super::geometry::DATA;
use crate::{
    math::{Quat, Vec3},
    peridynamics::{
        Contact, Error, HorizonRule, Implicit, LinearElastic, Liquid, Material, Matter, Node,
        Normalization, Obstacle, Part, Springs, System, MAX_PARTS,
    },
    physics::{contact_material::ContactMaterialNsc, Nsc},
};
pub(super) use container::{load as load_checkpoint, save as save_checkpoint};
use std::cell::RefCell;

thread_local! {
    static MODEL: RefCell<Option<System>> = const {RefCell::new(None)};
}

fn flag(value: f64) -> Option<bool> {
    match value {
        0. => Some(false),
        1. => Some(true),
        _ => None,
    }
}

fn xyz(values: &[f64]) -> Vec3 {
    Vec3::new(values[0], values[1], values[2])
}

/// Read [x, y, z, vx, vy, vz, volume, fixed] per node. Install a new
/// network only after its entire reference bond set has been constructed.
#[no_mangle]
pub extern "C" fn peri_new(
    young: f64,
    density: f64,
    horizon: f64,
    damping: f64,
    max_stretch: f64,
    gx: f64,
    gy: f64,
    gz: f64,
) -> i32 {
    let material = Material {
        young,
        density,
        damping,
        max_stretch,
    };
    create(|nodes| System::new(nodes, material, horizon, Vec3::new(gx, gy, gz)))
}

/// Use the same node layout as peri_new with a separate final break limit.
#[no_mangle]
pub extern "C" fn peri_new_implicit(
    young: f64,
    density: f64,
    horizon: f64,
    damping: f64,
    max_stretch: f64,
    gx: f64,
    gy: f64,
    gz: f64,
    break_stretch: f64,
    tolerance: f64,
    max_iterations: usize,
) -> i32 {
    let material = Material {
        young,
        density,
        damping,
        max_stretch,
    };
    let implicit = Implicit {
        break_stretch,
        tolerance,
        max_iterations,
    };
    create(|nodes| System::new_implicit(nodes, material, horizon, Vec3::new(gx, gy, gz), implicit))
}

/// Use the same node layout as peri_new with a linear elastic material.
#[no_mangle]
pub extern "C" fn peri_new_linear(
    young: f64,
    density: f64,
    horizon: f64,
    poisson: f64,
    gx: f64,
    gy: f64,
    gz: f64,
) -> i32 {
    let material = LinearElastic {
        young,
        density,
        poisson,
    };
    create(|nodes| System::new_linear(nodes, material, horizon, Vec3::new(gx, gy, gz)))
}

/// Use the same node layout as peri_new. A limit of -1 disables fracture.
#[no_mangle]
pub extern "C" fn peri_new_springs(
    density: f64,
    horizon: f64,
    stiffness: f64,
    damping: f64,
    limit: f64,
    gx: f64,
    gy: f64,
    gz: f64,
    compiled_quirks: i32,
) -> i32 {
    if !matches!(compiled_quirks, 0 | 1) {
        return -1;
    }
    let material = Springs {
        density,
        stiffness,
        damping,
        max_stretch: (limit != -1.).then_some(limit),
    };
    create(|nodes| {
        let mut model = System::new_springs(nodes, material, horizon, Vec3::new(gx, gy, gz))?;
        if compiled_quirks == 1 {
            model.set_compiled_quirks(true)?;
        }
        Ok(model)
    })
}

/// The layered ChPeridynamics::FillBox. The buffer holds the pose
/// (x, y, z, qw, qx, qy, qz), the box lengths and one x thickness per layer.
/// The result is horizon, collision radius, then per node x, y, z, volume,
/// boundary flag, layer and shared next layer (-1 for none). Returns the
/// number of values, or -1 for invalid input.
#[no_mangle]
pub extern "C" fn peri_fill_layers(
    spacing: f64,
    horizon_factor: f64,
    collision_factor: f64,
    randomness: f64,
    seed: u32,
    compiled_quirks: i32,
) -> i32 {
    DATA.with_borrow_mut(|data| {
        if data.len() < 11
            || data.len() > 10 + crate::peridynamics::MAX_LAYERS
            || !matches!(compiled_quirks, 0 | 1)
        {
            return -1;
        }
        let fill = crate::peridynamics::Fill {
            spacing,
            frame: crate::math::Frame {
                position: xyz(data),
                rotation: Quat::new(data[3], data[4], data[5], data[6]),
            },
            horizon_factor,
            collision_factor,
        };
        let Ok(layered) = fill.layered_box(
            xyz(&data[7..]),
            randomness,
            seed,
            &data[10..],
            compiled_quirks == 1,
        ) else {
            return -1;
        };
        let cloud = layered.cloud;
        let size = 2 + 7 * cloud.nodes.len();
        if data
            .try_reserve_exact(size.saturating_sub(data.len()))
            .is_err()
        {
            return -1;
        }
        data.clear();
        data.extend([cloud.horizon, cloud.collision_radius]);
        for (node, (layer, shared)) in cloud.nodes.iter().zip(layered.layers) {
            let p = node.position;
            data.extend([p.x, p.y, p.z, node.volume, u8::from(node.boundary) as f64]);
            data.extend([layer as f64, shared.map_or(-1., |l| l as f64)]);
        }
        data.len() as i32
    })
}

/// Most node indices of all parts of [peri_new_composite] together.
const MAX_MEMBERS: usize = 1_000_000;

/// Several matters in one network ([System::new_composite]). The buffer
/// holds `nodes` rows of peri_new, one mass (kg) per node, then per part a
/// kind and four parameters, its horizon (m; 0 takes `horizon`), its node
/// count and node indices. Kinds: 0 ChMatterPeriBB (Young's modulus in Pa,
/// damping in s, stretch limit, unused), 1 ChMatterPeriLinearElastic
/// (Young's modulus, Poisson's ratio, unused, unused), 2 springs (stiffness
/// in N/m, damping in N s/m, stretch limit or -1 for none, unused), 3 liquid
/// (density in kg/m³, viscosity in Pa s, pressure stiffness in m²/s²,
/// compiled quirks 0 or 1), 4 ChMatterPeriBBimplicit (Young's modulus in
/// Pa, damping in s, fracture stretch, break stretch). At most 100,000 nodes, [MAX_PARTS] parts and
/// [MAX_MEMBERS] indices in all parts together, checked before any
/// allocation; Wasm limits the bonds to 1,000,000. Returns the bond count,
/// or -1 for invalid input with the previous network kept.
#[no_mangle]
pub extern "C" fn peri_new_composite(nodes: u32, horizon: f64, gx: f64, gy: f64, gz: f64) -> i32 {
    composite(
        nodes as usize,
        PerNode::None(horizon),
        Vec3::new(gx, gy, gz),
    )
}

/// [System::new_composite_with_horizons]: the buffer of
/// [peri_new_composite] with one horizon (m) per node after the masses, and
/// every part horizon 0. `rule` is 0 for [HorizonRule::Mean] and 1 for
/// [HorizonRule::Compiled]. Returns the bond count, or -1 for invalid input
/// with the previous network kept.
#[no_mangle]
pub extern "C" fn peri_new_composite_horizons(
    nodes: u32,
    gx: f64,
    gy: f64,
    gz: f64,
    rule: u32,
) -> i32 {
    let Some(rule) = horizon_rule(rule) else {
        return -1;
    };
    composite(
        nodes as usize,
        PerNode::Horizons(rule),
        Vec3::new(gx, gy, gz),
    )
}

fn horizon_rule(code: u32) -> Option<HorizonRule> {
    [HorizonRule::Mean, HorizonRule::Compiled]
        .get(code as usize)
        .copied()
}

/// [System::new_composite_with_radii]: the buffer of
/// [peri_new_composite_horizons] with one collision radius (m) per node
/// after the horizons. Returns the bond count, or -1 for invalid input with
/// the previous network kept.
#[no_mangle]
pub extern "C" fn peri_new_composite_radii(
    nodes: u32,
    gx: f64,
    gy: f64,
    gz: f64,
    rule: u32,
) -> i32 {
    let Some(rule) = horizon_rule(rule) else {
        return -1;
    };
    composite(nodes as usize, PerNode::Radii(rule), Vec3::new(gx, gy, gz))
}

/// What a composite buffer holds per node after the masses.
#[derive(Clone, Copy)]
enum PerNode {
    /// Nothing: every node takes the parts' horizons or this one (m).
    None(f64),
    /// One horizon.
    Horizons(HorizonRule),
    /// One horizon, then one collision radius.
    Radii(HorizonRule),
}

/// A composite from the buffer, with the values `extra` per node after the
/// masses.
fn composite(n: usize, extra: PerNode, gravity: Vec3) -> i32 {
    let columns = match extra {
        PerNode::None(_) => 0,
        PerNode::Horizons(_) => 1,
        PerNode::Radii(_) => 2,
    };
    let per_node = 9 + columns;
    let model = DATA.with_borrow(|data| {
        if n == 0 || n > 100_000 || data.len() < per_node * n {
            return None;
        }
        let (rows, rest) = data.split_at(8 * n);
        let (masses, rest) = rest.split_at(n);
        let (horizons, rest) = rest.split_at(n * usize::from(columns > 0));
        let (radii, mut rest) = rest.split_at(n * usize::from(columns > 1));
        // The part headers first: counts, then the total, before allocating.
        let (mut scan, mut members) = (rest, 0usize);
        for _ in 0..=MAX_PARTS {
            let Some(&count) = scan.get(6) else { break };
            if !(count >= 0. && count <= n as f64 && count.fract() == 0.)
                || scan.len() < 7 + count as usize
            {
                return None;
            }
            members += count as usize;
            scan = &scan[7 + count as usize..];
        }
        if !scan.is_empty() || members > MAX_MEMBERS {
            return None;
        }
        let mut parts = Vec::new();
        while !rest.is_empty() {
            if parts.len() == MAX_PARTS || rest.len() < 7 {
                return None;
            }
            let count = rest[6];
            if !(count >= 0. && count <= n as f64 && count.fract() == 0.)
                || rest.len() < 7 + count as usize
            {
                return None;
            }
            let (head, tail) = rest.split_at(7 + count as usize);
            let mut indices = Vec::new();
            indices.try_reserve_exact(count as usize).ok()?;
            for &i in &head[7..] {
                if !(i >= 0. && i < n as f64 && i.fract() == 0.) {
                    return None;
                }
                indices.push(i as usize);
            }
            let matter = match head[0] {
                0. => Matter::Brittle(Material {
                    young: head[1],
                    density: 1.,
                    damping: head[2],
                    max_stretch: head[3],
                }),
                1. => Matter::Linear(LinearElastic {
                    young: head[1],
                    density: 1.,
                    poisson: head[2],
                }),
                2. => Matter::Springs(Springs {
                    density: 1.,
                    stiffness: head[1],
                    damping: head[2],
                    max_stretch: (head[3] >= 0.).then_some(head[3]),
                }),
                3. => Matter::Liquid(Liquid {
                    density: head[1],
                    viscosity: head[2],
                    pressure_stiffness: head[3],
                    compiled_quirks: flag(head[4])?,
                }),
                4. => Matter::Implicit {
                    material: Material {
                        young: head[1],
                        density: 1.,
                        damping: head[2],
                        max_stretch: head[3],
                    },
                    break_stretch: head[4],
                },
                _ => return None,
            };
            parts.push(Part {
                matter,
                nodes: indices,
                horizon: (head[5] != 0.).then_some(head[5]),
            });
            rest = tail;
        }
        let mut list = Vec::new();
        list.try_reserve_exact(n).ok()?;
        for row in rows.as_chunks::<8>().0 {
            list.push(Node {
                position: xyz(row),
                velocity: xyz(&row[3..]),
                volume: row[6],
                fixed: flag(row[7])?,
                boundary: false,
            });
        }
        match extra {
            PerNode::None(h) => System::new_composite(list, masses.to_vec(), parts, h, gravity),
            PerNode::Horizons(rule) => System::new_composite_with_horizons(
                list,
                masses.to_vec(),
                parts,
                horizons.to_vec(),
                gravity,
                rule,
            ),
            PerNode::Radii(rule) => System::new_composite_with_radii(
                list,
                masses.to_vec(),
                parts,
                horizons.to_vec(),
                radii.to_vec(),
                gravity,
                rule,
            ),
        }
        .ok()
    });
    let Some(model) = model else {
        return -1;
    };
    let count = model.bonds().len() as i32;
    MODEL.with(|slot| slot.replace(Some(model)));
    count
}

/// [System::set_compiled_quirks]: 1 gives the compiled
/// ChMatterPeriSpringsBreakable and breaking step of ChMatterPeriBBimplicit,
/// 0 the default. Returns 0, or -1 without a system with breakable springs
/// or implicit bonds or for another value.
#[no_mangle]
pub extern "C" fn peri_compiled_quirks(on: i32) -> i32 {
    MODEL.with_borrow_mut(|slot| match (slot, on) {
        (Some(model), 0 | 1) => model.set_compiled_quirks(on == 1).map_or(-1, |()| 0),
        _ => -1,
    })
}

/// [System::force_to_rest]: stop every node in place. Returns 0, or -1
/// without a network or on a numerical failure with the state kept.
#[no_mangle]
pub extern "C" fn peri_force_to_rest() -> i32 {
    MODEL.with_borrow_mut(|slot| match slot {
        Some(model) => model.force_to_rest().map_or(-1, |()| 0),
        None => -1,
    })
}

/// [System::set_solver]: the PSOR tolerance (m/s) and sweep limit of an
/// implicit system or of a composite with an implicit part. Returns 0, or
/// -1 for another system or invalid values with the settings kept.
#[no_mangle]
pub extern "C" fn peri_solver(tolerance: f64, max_iterations: u32) -> i32 {
    MODEL.with_borrow_mut(|slot| match slot {
        Some(model) => model
            .set_solver(tolerance, max_iterations as usize)
            .map_or(-1, |()| 0),
        None => -1,
    })
}

/// Write the part index of each bond in bond order (0 for one law).
/// Returns the bond count, or -1 without a network.
#[no_mangle]
pub extern "C" fn peri_bond_parts() -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        DATA.with_borrow_mut(|out| {
            let bonds = model.bonds();
            if out
                .try_reserve_exact(bonds.len().saturating_sub(out.len()))
                .is_err()
            {
                return -1;
            }
            out.clear();
            out.extend(bonds.iter().map(|b| b.material as f64));
            bonds.len() as i32
        })
    })
}

/// Initialize a liquid with the same particle rows as peri_new and no bonds.
#[no_mangle]
pub extern "C" fn peri_new_liquid(
    density: f64,
    horizon: f64,
    viscosity: f64,
    pressure_stiffness: f64,
    gx: f64,
    gy: f64,
    gz: f64,
    compiled_quirks: i32,
) -> i32 {
    if !matches!(compiled_quirks, 0 | 1) {
        return -1;
    }
    let material = Liquid {
        density,
        viscosity,
        pressure_stiffness,
        compiled_quirks: compiled_quirks == 1,
    };
    create(|nodes| System::new_liquid(nodes, material, horizon, Vec3::new(gx, gy, gz)))
}

fn create(build: impl FnOnce(Vec<Node>) -> Result<System, Error>) -> i32 {
    let model = DATA.with_borrow(|data| {
        if data.is_empty() || data.len() > 8 * 100_000 || !data.len().is_multiple_of(8) {
            return None;
        }
        let mut nodes = Vec::new();
        nodes.try_reserve_exact(data.len() / 8).ok()?;
        for row in data.as_chunks::<8>().0 {
            nodes.push(Node {
                position: xyz(row),
                velocity: xyz(&row[3..]),
                volume: row[6],
                fixed: flag(row[7])?,
                boundary: false,
            });
        }
        build(nodes).ok()
    });
    let Some(model) = model else {
        return -1;
    };
    let count = model.bonds().len() as i32;
    MODEL.with(|slot| slot.replace(Some(model)));
    count
}

/// Write weighted volume, dilatation and elastic energy for each linear node.
#[no_mangle]
pub extern "C" fn peri_linear_state() -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        node_rows(model.response().fields.iter().map(|field| {
            [
                field.weighted_volume,
                field.dilatation,
                field.elastic_energy,
            ]
        }))
    })
}

/// Write density, pressure and current volume for each liquid particle.
#[no_mangle]
pub extern "C" fn peri_liquid_state() -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        node_rows(
            model
                .response()
                .liquid
                .iter()
                .map(|field| [field.density, field.pressure, field.volume]),
        )
    })
}

fn node_rows(rows: impl ExactSizeIterator<Item = [f64; 3]>) -> i32 {
    if rows.len() == 0 {
        return -1;
    }
    DATA.with_borrow_mut(|out| {
        let size = 3 * rows.len();
        if out
            .try_reserve_exact(size.saturating_sub(out.len()))
            .is_err()
        {
            return -1;
        }
        out.clear();
        for row in rows {
            out.extend(row);
        }
        out.len() as i32
    })
}

/// Select normalization by intact bonds (0) or the reference network (1).
#[no_mangle]
pub extern "C" fn peri_normalization(mode: u32) -> i32 {
    let normalization = match mode {
        0 => Normalization::Intact,
        1 => Normalization::Reference,
        _ => return -1,
    };
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        model.set_normalization(normalization).map_or(-1, |()| 0)
    })
}

/// Intact, fractured, broken, then first fracture and break times (-1 if absent).
#[no_mangle]
pub extern "C" fn peri_damage() -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        let damage = model.damage();
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                damage.intact as f64,
                damage.fractured as f64,
                damage.broken as f64,
                damage.first_fracture_time.unwrap_or(-1.),
                damage.first_break_time.unwrap_or(-1.),
            ]);
            out.len() as i32
        })
    })
}

/// Return translational, rotational, potential, elastic and total energy.
#[no_mangle]
pub extern "C" fn peri_energy() -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        let Ok(energy) = model.energy() else {
            return -1;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                energy.translation,
                energy.rotation,
                energy.potential,
                energy.elastic,
                energy.total,
            ]);
            out.len() as i32
        })
    })
}

/// Supply one boundary flag per node and a common sphere contact material.
#[no_mangle]
pub extern "C" fn peri_contact(
    radius: f64,
    friction: f64,
    restitution: f64,
    bounce_threshold: f64,
    recovery: f64,
    max_recovery_speed: f64,
) -> i32 {
    let contact = Contact {
        radius,
        material: Nsc {
            friction,
            restitution,
            bounce_threshold,
            recovery,
            max_recovery_speed,
        },
    };
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        DATA.with_borrow(|data| {
            if data.len() != model.nodes().len() {
                return -1;
            }
            let Some(flags) = data.iter().copied().map(flag).collect::<Option<Vec<_>>>() else {
                return -1;
            };
            model.set_contact(contact, &flags).map_or(-1, |()| 0)
        })
    })
}

/// [System::set_contact_quirks]: 1 lets nodes joined by an intact bond
/// collide, as compiled; 0 restores the default. Returns 0, or -1 without
/// contact, after the first step or for another value.
#[no_mangle]
pub extern "C" fn peri_contact_quirks(on: i32) -> i32 {
    MODEL.with_borrow_mut(|slot| match (slot, on) {
        (Some(model), 0 | 1) => model.set_contact_quirks(on == 1).map_or(-1, |()| 0),
        _ => -1,
    })
}

/// [System::set_surfaces]: one contact surface per part (one for a system
/// of one law) as [friction, restitution, cohesion (N), damping factor (s),
/// compliance (m/N), tangential compliance (m/N)], read in single
/// precision as ChContactMaterialNSC stores them, then one collision radius
/// (m) per node. `parts` must match the system; the buffer length is checked
/// before any allocation. Returns 0, or -1 with the system unchanged.
#[no_mangle]
pub extern "C" fn peri_surfaces(parts: u32) -> i32 {
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        let count = parts as usize;
        let n = model.nodes().len();
        if count != model.parts().len().max(1) {
            return -1;
        }
        DATA.with_borrow(|data| {
            if data.len() != 6 * count + n {
                return -1;
            }
            let (rows, radii) = data.split_at(6 * count);
            let mut materials = Vec::with_capacity(count);
            for row in rows.as_chunks::<6>().0 {
                let mut m = ContactMaterialNsc::default();
                let [mu, e, cohesion, damping, compliance, compliance_t] = row.map(|v| v as f32);
                m.friction.static_friction = mu;
                m.friction.sliding_friction = mu;
                m.friction.restitution = e;
                m.cohesion = cohesion;
                m.dampingf = damping;
                m.compliance = compliance;
                m.compliance_t = compliance_t;
                materials.push(m);
            }
            model
                .set_surfaces(materials, radii.to_vec())
                .map_or(-1, |()| 0)
        })
    })
}

/// Enable scalar sphere contact for the cloud and projectile.
#[no_mangle]
pub extern "C" fn peri_projectile_envelopes(node: f64, sphere: f64) -> i32 {
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        model
            .set_projectile_envelopes([node, sphere])
            .map_or(-1, |()| 0)
    })
}

/// Use scalar fragment and fixed-box contacts.
#[no_mangle]
pub extern "C" fn peri_fragment_envelopes(node: f64, floor: f64, margin: f64) -> i32 {
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        model
            .set_fragment_envelopes([node, floor, margin])
            .map_or(-1, |()| 0)
    })
}

/// Replace all obstacles using 12 doubles per record. The first field
/// selects a moving sphere (0) or a fixed oriented box (1).
#[no_mangle]
pub extern "C" fn peri_obstacles() -> i32 {
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        DATA.with_borrow(|data| {
            if data.len() > 12 * 256 || !data.len().is_multiple_of(12) {
                return -1;
            }
            let count = data.len() / 12;
            let mut obstacles = Vec::with_capacity(count);
            for row in data.as_chunks::<12>().0 {
                let position = xyz(&row[1..]);
                obstacles.push(match row[0] {
                    0. => Obstacle::Sphere {
                        position,
                        velocity: xyz(&row[4..]),
                        spin: xyz(&row[7..]),
                        radius: row[10],
                        mass: row[11],
                    },
                    1. if row[11] == 0. => Obstacle::Box {
                        position,
                        lengths: xyz(&row[4..]),
                        rotation: Quat::new(row[7], row[8], row[9], row[10]),
                    },
                    _ => return -1,
                });
            }
            model.set_obstacles(obstacles).map_or(-1, |()| count as i32)
        })
    })
}

/// Write current obstacle poses and sphere velocities in input order.
#[no_mangle]
pub extern "C" fn peri_obstacle_state() -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            if out.try_reserve_exact(12 * model.obstacles().len()).is_err() {
                return -1;
            }
            for obstacle in model.obstacles() {
                match obstacle {
                    Obstacle::Sphere {
                        position,
                        velocity,
                        spin,
                        radius,
                        mass,
                    } => {
                        out.push(0.);
                        for v in [position, velocity, spin] {
                            out.extend([v.x, v.y, v.z]);
                        }
                        out.extend([*radius, *mass]);
                    }
                    Obstacle::Box {
                        position,
                        lengths,
                        rotation,
                    } => {
                        out.push(1.);
                        for v in [position, lengths] {
                            out.extend([v.x, v.y, v.z]);
                        }
                        out.extend([rotation.w, rotation.x, rotation.y, rotation.z, 0.]);
                    }
                }
            }
            out.len() as i32
        })
    })
}

/// Write [a, b, nx, ny, nz, jx, jy, jz, penetration] per impact.
#[no_mangle]
pub extern "C" fn peri_impacts() -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        DATA.with_borrow_mut(|out| {
            let impacts = model.impacts();
            let size = 9 * impacts.len();
            if out
                .try_reserve_exact(size.saturating_sub(out.len()))
                .is_err()
            {
                return -1;
            }
            out.clear();
            for hit in impacts {
                let n = hit.normal;
                let j = hit.impulse;
                out.extend([
                    hit.a as f64,
                    hit.b as f64,
                    n.x,
                    n.y,
                    n.z,
                    j.x,
                    j.y,
                    j.z,
                    hit.penetration,
                ]);
            }
            out.len() as i32
        })
    })
}

/// Read one external XYZ load per node, or an empty buffer for no loads.
/// Return the number of bonds broken by this step.
#[no_mangle]
pub extern "C" fn peri_step(dt: f64) -> i32 {
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        DATA.with_borrow(|data| {
            if !data.is_empty() && data.len() != 3 * model.nodes().len() {
                return -1;
            }
            let loads: Vec<_> = data.as_chunks::<3>().0.iter().map(|row| xyz(row)).collect();
            match model.step(dt, &loads) {
                Ok(count) => count as i32,
                Err(Error::NonConvergence) => -2,
                Err(_) => -1,
            }
        })
    })
}

/// Write time, stored elastic energy and pending fracture count, then
/// ten values per node and four per bond in the original index order.
#[no_mangle]
pub extern "C" fn peri_state() -> i32 {
    state(false)
}

/// Append the pending break count to the header and a fracture flag to
/// each bond row. The node layout remains unchanged.
#[no_mangle]
pub extern "C" fn peri_state_implicit() -> i32 {
    state(true)
}

fn state(extended: bool) -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        let response = model.response();
        DATA.with_borrow_mut(|out| {
            let extra = usize::from(extended);
            let size = 3 + extra + 10 * model.nodes().len() + (4 + extra) * model.bonds().len();
            if out
                .try_reserve_exact(size.saturating_sub(out.len()))
                .is_err()
            {
                return -1;
            }
            out.clear();
            out.extend([
                model.time(),
                response.elastic_energy,
                response.fractures.len() as f64,
            ]);
            if extended {
                out.push(response.breaks.len() as f64);
            }
            for (node, force) in model.nodes().iter().zip(response.forces.iter().copied()) {
                for v in [node.position, node.velocity, force] {
                    out.extend([v.x, v.y, v.z]);
                }
                out.push(u8::from(node.boundary) as f64);
            }
            for bond in model.bonds() {
                out.extend([
                    bond.a as f64,
                    bond.b as f64,
                    bond.rest,
                    u8::from(bond.broken) as f64,
                ]);
                if extended {
                    out.push(u8::from(bond.fractured) as f64);
                }
            }
            out.len() as i32
        })
    })
}
