//! Exports for `rust/src/utils/generators.rs` (ChGenerator and
//! ChMixtureIngredient). A call in two parts lets JavaScript refuse points:
//! `generator_points` or `generator_grid_points`, then `generator_create`.
use super::{
    any_geometry,
    body_shapes::write_body,
    contact_material::{material_values, method, nsc, smc},
    geometry::DATA,
    sampling::{few_sites_of, volume_of, ENGINE, SAMPLER},
    WORLD,
};
use crate::{
    math::Vec3,
    physics::contact_material::{ContactMaterial, ContactMethod},
    sampling::{RandomEngine, Sampler, Volume},
    utils::generators::{Generator, MixtureType, MAX_BODIES},
};
use std::cell::RefCell;

/// Most generators of an instance.
const MAX_GENERATORS: usize = 64;

/// The points of a call that has no bodies yet, with the engine before them
/// and the sampler after them.
struct Pending {
    generator: usize,
    points: Vec<Vec3>,
    engine: RandomEngine,
    sampler: Option<Sampler>,
}

thread_local! {
    static GENERATORS: RefCell<Vec<(ContactMethod, Generator)>> = const { RefCell::new(Vec::new()) };
    static PENDING: RefCell<Option<Pending>> = const { RefCell::new(None) };
}

fn with<T>(index: usize, f: impl FnOnce(ContactMethod, &mut Generator) -> Option<T>) -> Option<T> {
    GENERATORS.with_borrow_mut(|list| {
        let (method, generator) = list.get_mut(index)?;
        f(*method, generator)
    })
}

/// A generator for contact method 0 NSC or 1 SMC. Returns its index, or -1
/// after 64 of them.
#[no_mangle]
pub extern "C" fn generator_new(code: u32, compiled_quirks: bool) -> i32 {
    let Some(method) = method(code) else {
        return -1;
    };
    GENERATORS.with_borrow_mut(|list| {
        if list.len() >= MAX_GENERATORS {
            return -1;
        }
        let mut generator = Generator::new(method);
        generator.set_compiled_quirks(compiled_quirks);
        list.push((method, generator));
        list.len() as i32 - 1
    })
}

/// `AddMixtureIngredient` with the type 0 sphere, 1 ellipsoid, 2 box,
/// 3 cylinder, 4 cone or 5 capsule. Returns the index, or -1.
#[no_mangle]
pub extern "C" fn generator_add_ingredient(index: usize, kind: u32, ratio: f64) -> i32 {
    let kind = match kind {
        0 => MixtureType::Sphere,
        1 => MixtureType::Ellipsoid,
        2 => MixtureType::Box,
        3 => MixtureType::Cylinder,
        4 => MixtureType::Cone,
        5 => MixtureType::Capsule,
        _ => return -1,
    };
    with(index, |_, g| {
        g.add_mixture_ingredient(kind, ratio)?;
        Some(g.mixture_mut().len() as i32 - 1)
    })
    .unwrap_or(-1)
}

/// A setter of an ingredient with the values in DATA: 1 default material (the
/// fields of `contact_material_default`), 2 default density, 3 default size,
/// 4 to 8 distribution of friction, cohesion, Young's modulus, Poisson ratio
/// and restitution (mean, standard deviation, min, max), 9 of the density,
/// 10 of the size (mean, standard deviation, min xyz, max xyz).
#[no_mangle]
pub extern "C" fn generator_ingredient_set(index: usize, ingredient: usize, item: u32) -> bool {
    let values = DATA.with_borrow(|v| if v.len() <= 16 { v.clone() } else { Vec::new() });
    with(index, |method, g| {
        let m = g.mixture_mut().get_mut(ingredient)?;
        let material = match (item, method) {
            (1, ContactMethod::Nsc) => Some(ContactMaterial::Nsc(nsc(&values)?)),
            (1, ContactMethod::Smc) => Some(ContactMaterial::Smc(smc(&values)?)),
            _ => None,
        };
        if let Some(material) = material {
            return Some(m.set_default_material(material));
        }
        Some(match (item, values.as_slice()) {
            (2, &[density]) => m.set_default_density(density),
            (3, &[x, y, z]) => m.set_default_size(Vec3::new(x, y, z)),
            (4..=8, &[a, b, c, d]) => {
                let [a, b, c, d] = [a, b, c, d].map(|x| x as f32);
                match item {
                    4 => m.set_distribution_friction(a, b, c, d),
                    5 => m.set_distribution_cohesion(a, b, c, d),
                    6 => m.set_distribution_young(a, b, c, d),
                    7 => m.set_distribution_poisson(a, b, c, d),
                    _ => m.set_distribution_restitution(a, b, c, d),
                }
            }
            (9, &[a, b, c, d]) => m.set_distribution_density(a, b, c, d),
            (10, &[mean, stddev, a, b, c, d, e, f]) => {
                m.set_distribution_size(mean, stddev, Vec3::new(a, b, c), Vec3::new(d, e, f))
            }
            _ => false,
        })
    })
    .unwrap_or(false)
}

/// `SetStartTag`.
#[no_mangle]
pub extern "C" fn generator_set_start_tag(index: usize, tag: i32) -> bool {
    with(index, |_, g| {
        g.set_start_tag(tag);
        Some(())
    })
    .is_some()
}

/// The step in s that makes the impulse of an NSC cohesion.
#[no_mangle]
pub extern "C" fn generator_set_cohesion_step(index: usize, step: f64) -> bool {
    with(index, |_, g| Some(g.set_cohesion_step(step))).unwrap_or(false)
}

fn pend(
    index: usize,
    volume: Option<Volume>,
    center: Vec3,
    sampler: impl FnOnce(&Generator) -> Option<Sampler>,
    keep: bool,
) -> i32 {
    PENDING.set(None);
    let made = with(index, |_, g| {
        let (volume, mut sampler) = (volume?, sampler(g)?);
        few_sites_of(&sampler, volume).then_some(())?;
        let engine = ENGINE.get();
        let mut draws = engine;
        let points = sampler.sample(&mut draws, center, volume)?;
        (points.len() <= MAX_BODIES).then(|| {
            ENGINE.set(draws);
            Pending {
                generator: index,
                points,
                engine,
                sampler: keep.then_some(sampler),
            }
        })
    });
    let Some(made) = made else { return -1 };
    DATA.with_borrow_mut(|v| {
        v.clear();
        v.extend(made.points.iter().flat_map(|p| [p.x, p.y, p.z]));
        PENDING.set(Some(made));
        v.len() as i32
    })
}

/// The points of a `CreateObjects` call with the sampler of this instance, in
/// a volume of `sample_points` (radii and half heights as `float`). Returns
/// the number of values in DATA, or -1. The engine of the instance has made
/// the draws of a Poisson disk, so that the choice of the points can draw from
/// it as in C++; the sampler changes only with `generator_create`.
#[no_mangle]
pub extern "C" fn generator_points(
    index: usize,
    volume: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    a: f64,
    b: f64,
    c: f64,
) -> i32 {
    let single = |x: f64| if volume == 0 { x } else { f64::from(x as f32) };
    let volume = volume_of(volume, single(a), single(b), single(c));
    let prepared = |g: &Generator| {
        let mut sampler = SAMPLER.with_borrow(Clone::clone)?;
        g.prepare(&mut sampler)?;
        Some(sampler)
    };
    pend(index, volume, Vec3::new(cx, cy, cz), prepared, true)
}

/// The same for `CreateObjectsBox` with the spacings (sx, sy, sz) of a grid.
#[no_mangle]
pub extern "C" fn generator_grid_points(
    index: usize,
    sx: f64,
    sy: f64,
    sz: f64,
    cx: f64,
    cy: f64,
    cz: f64,
    hx: f64,
    hy: f64,
    hz: f64,
) -> i32 {
    let volume = Some(Volume::Box(Vec3::new(hx, hy, hz)));
    let grid = |g: &Generator| g.grid_sampler(Vec3::new(sx, sy, sz));
    pend(index, volume, Vec3::new(cx, cy, cz), grid, false)
}

/// Bodies at the points of the last call, which this one uses up, with one
/// flag for each in DATA (0 leaves the point out) and the velocity
/// (vx, vy, vz); also in the system when `in_system` is set. Returns the
/// number of new bodies, or -1 with the engine as it was before the points and
/// the rest unchanged.
#[no_mangle]
pub extern "C" fn generator_create(
    index: usize,
    vx: f64,
    vy: f64,
    vz: f64,
    in_system: bool,
) -> i32 {
    let Some(pending) = PENDING.take() else {
        return -1;
    };
    let before = pending.engine;
    let made = create(index, pending, Vec3::new(vx, vy, vz), in_system);
    made.map_or_else(
        || {
            ENGINE.set(before);
            -1
        },
        |n| n as i32,
    )
}

fn create(index: usize, pending: Pending, velocity: Vec3, in_system: bool) -> Option<usize> {
    if pending.generator != index {
        return None;
    }
    let flags = DATA.with_borrow(|v| {
        (v.len() == pending.points.len()).then(|| v.iter().map(|&x| x != 0.).collect::<Vec<_>>())
    })?;
    // All generators of an instance share the limit of one.
    let held: usize = GENERATORS.with_borrow(|l| l.iter().map(|(_, g)| g.bodies().len()).sum());
    if held + flags.iter().filter(|&&x| x).count() > MAX_BODIES {
        return None;
    }
    let mut engine = ENGINE.get();
    let made = with(index, |_, g| {
        let (points, flags) = (&pending.points, Some(&flags[..]));
        if in_system {
            WORLD.with_borrow_mut(|w| g.create_at(Some(w), &mut engine, points, flags, velocity))
        } else {
            g.create_at(None, &mut engine, points, flags, velocity)
        }
    })?;
    ENGINE.set(engine);
    if let Some(sampler) = pending.sampler {
        SAMPLER.set(Some(sampler));
    }
    Some(made.len())
}

/// Write a body: the ingredient, the type, the tag, the density, the size,
/// the velocity, the index in the system (-1 without one), the counted fields
/// of the material, then the body as `body_shapes_state` does. 0 past the
/// last body.
#[no_mangle]
pub extern "C" fn generator_body(index: usize, body: usize) -> usize {
    with(index, |_, g| {
        let b = g.bodies().get(body)?;
        let mut out = vec![b.ingredient as f64, f64::from(b.kind as u8)];
        out.extend([f64::from(b.tag), b.density, b.size.x, b.size.y, b.size.z]);
        out.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
        out.push(b.id.map_or(-1., |id| id as f64));
        let material = material_values(&b.material);
        out.push(material.len() as f64);
        out.extend(material.into_iter().map(f64::from));
        write_body(&mut out, &b.body);
        let len = out.len();
        DATA.set(out);
        Some(len)
    })
    .unwrap_or(0)
}

/// Write the number of bodies held, `GetTotalNumBodies`, `GetTotalMass` and
/// `GetTotalVolume`. Returns 4, or 0 without the generator.
#[no_mangle]
pub extern "C" fn generator_totals(index: usize) -> usize {
    with(index, |_, g| {
        let counts = [g.bodies().len() as f64, g.total_num_bodies() as f64];
        DATA.set(vec![counts[0], counts[1], g.total_mass(), g.total_volume()]);
        Some(4)
    })
    .unwrap_or(0)
}

/// The text of `writeObjectInfo` in the byte buffer. Returns its length, or 0
/// without a body or when a body has left the system.
#[no_mangle]
pub extern "C" fn generator_object_info(index: usize) -> usize {
    any_geometry::output(with(index, |_, g| {
        WORLD.with_borrow(|w| g.object_info(Some(w)))
    }))
}
