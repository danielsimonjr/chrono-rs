//! The creators, samplers, emitter and processors of particlefactory for
//! JavaScript. Each instance owns one ChRandom stream and registries of
//! creators, sources and processors. Calls that write numbers use DATA.
//! Callbacks run in JavaScript: a result lists the creators whose callback
//! follows the particle, in the order of the calls.
use super::geometry::DATA;
use crate::{
    distribution::{Distribution, Random},
    geometry::Cuboid,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    particle::{
        creator::{
            Boxes, ConvexHulls, Creator, Cylinders, Families, FamilyMode, Kind, Particle, Shared,
            Shavings, Solid, Spheres,
        },
        event::MassDistribution,
        processor::{EventTrigger, FlowInRectangle, ProcessEvent, Processor, Tracked},
        source::{
            AnyDirection, ConstantDirection, FlowMode, OnGeometry, OutletGeometry, RandomAlignment,
            RandomPosition, RandomVelocity, Source,
        },
    },
};
use std::cell::{Cell, RefCell};
use std::rc::Rc;

const MAX_CREATORS: usize = 128;
const MAX_FAMILIES: usize = 128;
const MAX_SOURCES: usize = 32;
const MAX_PROCESSORS: usize = 32;
/// Points of one tabulated law. With five laws per creator all tables stay
/// below 30 MB.
const MAX_TABLE: usize = 1000;
/// Sphere centers, hull vertices and faces of all births of one call.
const MAX_SHAPE_POINTS: usize = 200_000;
const MAX_BINS: usize = 100;
const MAX_BODIES: usize = 100_000;

thread_local! {
    static STREAM: RefCell<Random> = RefCell::new(Random::new(5489));
    static LAW: RefCell<Option<Distribution>> = const { RefCell::new(None) };
    static CREATORS: RefCell<Vec<Shared>> = const { RefCell::new(Vec::new()) };
    static SOURCES: RefCell<Vec<Source>> = const { RefCell::new(Vec::new()) };
    static PROCESSORS: RefCell<Vec<Processor>> = const { RefCell::new(Vec::new()) };
    // Handles of the creators of the current particle, innermost first.
    static TRAIL: RefCell<Vec<usize>> = const { RefCell::new(Vec::new()) };
    static SHAPE_POINTS: Cell<usize> = const { Cell::new(0) };
}

/// Restart the stream like ChRandom::SetSeed. Returns 0 outside `[0, 2^32)`.
#[no_mangle]
pub extern "C" fn factory_seed(seed: f64) -> u32 {
    STREAM.with_borrow_mut(|s| s.set_seed(seed)) as u32
}

/// ChRandom::Get.
#[no_mangle]
pub extern "C" fn factory_draw() -> f64 {
    STREAM.with_borrow_mut(Random::get)
}

/// Law for the next setter: 0 constant, 1 uniform, 2 normal, 3 Weibull,
/// 4 Zhang with parameters a and b, or 5 continuum and 6 discrete from the
/// x, y pairs in DATA.
#[no_mangle]
pub extern "C" fn factory_law(kind: u32, a: f64, b: f64) -> u32 {
    let law = match kind {
        0 => Distribution::constant(a),
        1 => Distribution::uniform(a, b),
        2 => Distribution::normal(a, b),
        3 => Distribution::weibull(a, b),
        4 => Distribution::zhang(a, b),
        5 | 6 => DATA.with_borrow(|data| {
            let (points, []) = data.as_chunks::<2>() else {
                return None;
            };
            if points.len() > MAX_TABLE {
                return None;
            }
            if kind == 5 {
                Distribution::continuum(points)
            } else {
                Distribution::discrete(points)
            }
        }),
        _ => None,
    };
    let valid = law.is_some();
    if valid {
        LAW.set(law);
    }
    valid as u32
}

fn solid_points(solid: &Solid) -> usize {
    match solid {
        Solid::Spheres { centers, .. } => centers.len(),
        Solid::ConvexHull(mesh) => mesh.vertices().len() + mesh.faces().len(),
        _ => 0,
    }
}

/// Creates creator `kind`: 0 spheres, 1 boxes, 2 cylinders, 3 convex hulls,
/// 4 shavings, 5 families. Returns the handle or `u32::MAX`.
#[no_mangle]
pub extern "C" fn factory_creator(kind: u32) -> u32 {
    let kind = match kind {
        0 => Kind::Spheres(Spheres::default()),
        1 => Kind::Boxes(Boxes::default()),
        2 => Kind::Cylinders(Cylinders::default()),
        3 => Kind::ConvexHulls(ConvexHulls::default()),
        4 => Kind::Shavings(Shavings::default()),
        5 => Kind::Families(Families::default()),
        _ => return u32::MAX,
    };
    CREATORS.with_borrow_mut(|all| {
        let handle = all.len();
        if handle >= MAX_CREATORS {
            return u32::MAX;
        }
        let mut creator = Creator::new(kind);
        creator.register_add_body_callback(Some(Rc::new(RefCell::new(
            move |p: &mut Particle, _: Frame, _: &Kind| {
                let first = TRAIL.with_borrow_mut(|trail| {
                    trail.push(handle);
                    trail.len() == 1
                });
                if first {
                    SHAPE_POINTS.set(SHAPE_POINTS.get() + solid_points(&p.solid));
                }
                if SHAPE_POINTS.get() > MAX_SHAPE_POINTS {
                    // A particle without a mass ends the emission.
                    p.mass = f64::NAN;
                }
            },
        ))));
        all.push(creator.shared());
        handle as u32
    })
}

fn creator(handle: u32) -> Option<Shared> {
    CREATORS.with_borrow(|all| all.get(handle as usize).cloned())
}

/// Gives the last law to a creator: field 0 density, 1 diameter, X size or
/// chord, 2 the Y and Z ratio, length factor or length ratio, 3 the Z ratio
/// or twist U, 4 twist V.
#[no_mangle]
pub extern "C" fn factory_creator_law(handle: u32, field: u32) -> u32 {
    let Some(creator) = creator(handle) else {
        return 0;
    };
    let creator = &mut *creator.borrow_mut();
    let Some(law) = LAW.with_borrow(Clone::clone) else {
        return 0;
    };
    match (&mut creator.kind, field) {
        (Kind::Spheres(c), 0) => c.set_density_distribution(law),
        (Kind::Spheres(c), 1) => c.set_diameter_distribution(law),
        (Kind::Boxes(c), 0) => c.set_density_distribution(law),
        (Kind::Boxes(c), 1) => c.set_x_size_distribution(law),
        (Kind::Boxes(c), 2) => c.set_size_ratio_yz_distribution(law),
        (Kind::Boxes(c), 3) => c.set_size_ratio_z_distribution(law),
        (Kind::Cylinders(c), 0) => c.set_density_distribution(law),
        (Kind::Cylinders(c), 1) => c.set_diameter_distribution(law),
        (Kind::Cylinders(c), 2) => c.set_length_factor_distribution(law),
        (Kind::ConvexHulls(c), 0) => c.set_density_distribution(law),
        (Kind::ConvexHulls(c), 1) => c.set_chord_distribution(law),
        (Kind::ConvexHulls(c), 2) => c.set_size_ratio_yz_distribution(law),
        (Kind::ConvexHulls(c), 3) => c.set_size_ratio_z_distribution(law),
        (Kind::Shavings(c), 0) => c.set_density_distribution(law),
        (Kind::Shavings(c), 1) => c.set_diameter_distribution(law),
        (Kind::Shavings(c), 2) => c.set_length_ratio_distribution(law),
        (Kind::Shavings(c), 3) => c.set_twist_distribution_u(law),
        (Kind::Shavings(c), 4) => c.set_twist_distribution_v(law),
        _ => return 0,
    }
    1
}

fn flag(value: f64) -> Option<bool> {
    match value {
        0. => Some(false),
        1. => Some(true),
        _ => None,
    }
}

fn whole(value: f64, limit: f64) -> Option<f64> {
    (value.fract() == 0. && (0.0..=limit).contains(&value)).then_some(value)
}

fn set_creator(c: &mut Creator, field: u32, value: f64) -> Option<()> {
    match (field, &mut c.kind) {
        (0, _) => c.set_add_collision_shape(flag(value)?),
        (1, _) => c.set_add_visualization_asset(flag(value)?),
        (2, Kind::ConvexHulls(h)) => h.set_npoints(whole(value, 1e6)? as usize)?,
        (3, Kind::Shavings(s)) => s.set_spheres_spacing_factor(value)?,
        (4, Kind::Families(f)) => f.set_probability_mode(if flag(value)? {
            FamilyMode::Mass
        } else {
            FamilyMode::Count
        }),
        (5, Kind::Families(f)) => f.reset(),
        (6, Kind::Families(f)) => f.setup()?,
        (7, Kind::Families(f)) => f.setup_compiled()?,
        _ => return None,
    }
    Some(())
}

/// Sets field 0 collision shape, 1 visual asset, 2 hull points, 3 spacing
/// factor or 4 probability mode (0 count, 1 mass), or runs 5 Reset, 6 Setup
/// or 7 the compiled Setup.
#[no_mangle]
pub extern "C" fn factory_creator_set(handle: u32, field: u32, value: f64) -> u32 {
    creator(handle)
        .and_then(|c| set_creator(&mut c.borrow_mut(), field, value))
        .is_some() as u32
}

/// AddFamily.
#[no_mangle]
pub extern "C" fn factory_creator_add(handle: u32, family: u32, probability: f64) -> u32 {
    let (Some(parent), Some(child)) = (creator(handle), creator(family)) else {
        return 0;
    };
    let mut parent = parent.borrow_mut();
    let Kind::Families(f) = &mut parent.kind else {
        return 0;
    };
    if f.obtained_percentuals().len() >= MAX_FAMILIES {
        return 0;
    }
    f.add_family(child, probability).is_some() as u32
}

fn publish(values: Vec<f64>) -> usize {
    let n = values.len();
    DATA.set(values);
    n
}

/// Writes the probability mode and GetObtainedPercentuals.
#[no_mangle]
pub extern "C" fn factory_creator_shares(handle: u32) -> usize {
    let Some(creator) = creator(handle) else {
        return 0;
    };
    let creator = creator.borrow();
    let Kind::Families(f) = &creator.kind else {
        return 0;
    };
    let mode = (f.probability_mode() == FamilyMode::Mass) as u8;
    let shares = f.obtained_percentuals().iter().copied();
    publish(std::iter::once(f64::from(mode)).chain(shares).collect())
}

fn vector(a: &[f64], i: usize) -> Vec3 {
    Vec3::new(a[i], a[i + 1], a[i + 2])
}

/// Position and quaternion wxyz at `a[i..i + 7]`.
fn pose(a: &[f64], i: usize) -> Option<Frame> {
    let q = Quat::new(a[i + 3], a[i + 4], a[i + 5], a[i + 6]);
    let norm = q.norm();
    let valid = a[i..i + 7].iter().all(|v| v.is_finite()) && norm.is_finite();
    (valid && norm >= f64::MIN_POSITIVE).then(|| Frame::new(vector(a, i), q))
}

fn push_vector(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

fn push_pose(out: &mut Vec<f64>, f: Frame) {
    push_vector(out, f.position);
    out.push(f.rotation.w);
    push_vector(out, f.rotation.vector());
}

/// Mass, inertia (xx yy zz xy xz yz), pose, velocity, angular velocity,
/// flags, solid kind, then the counted trail and the counted solid.
fn record(out: &mut Vec<f64>, p: &Particle, trail: &[usize]) {
    let i = p.inertia;
    out.push(p.mass);
    out.extend([i[0][0], i[1][1], i[2][2], i[0][1], i[0][2], i[1][2]]);
    push_pose(out, p.frame);
    push_vector(out, p.velocity);
    push_vector(out, p.angular_velocity);
    out.extend([p.collides as u8, p.visible as u8].map(f64::from));
    let mut solid = Vec::new();
    let kind = match &p.solid {
        Solid::Sphere(s) => {
            solid.push(s.radius());
            0.
        }
        Solid::Box(b) => {
            push_vector(&mut solid, b.lengths());
            1.
        }
        Solid::CylinderY(c) => {
            solid.extend([c.radius(), c.height()]);
            2.
        }
        Solid::ConvexHull(mesh) => {
            solid.push(mesh.vertices().len() as f64);
            mesh.vertices()
                .iter()
                .for_each(|&v| push_vector(&mut solid, v));
            solid.extend(mesh.faces().iter().flatten().map(|&i| i as f64));
            3.
        }
        Solid::Spheres { radius, centers } => {
            solid.push(*radius);
            centers.iter().for_each(|&c| push_vector(&mut solid, c));
            4.
        }
    };
    out.extend([kind, trail.len() as f64]);
    out.extend(trail.iter().map(|&h| h as f64));
    out.push(solid.len() as f64);
    out.append(&mut solid);
}

/// RandomGenerateAndCallbacks at the pose in DATA. Writes one particle, or
/// returns 0 with the stream unchanged.
#[no_mangle]
pub extern "C" fn factory_generate(handle: u32) -> usize {
    let Some(pose) = DATA.with_borrow(|a| (a.len() == 7).then(|| pose(a, 0))?) else {
        return 0;
    };
    let Some(creator) = creator(handle) else {
        return 0;
    };
    TRAIL.with_borrow_mut(Vec::clear);
    SHAPE_POINTS.set(0);
    let particle = STREAM.with_borrow_mut(|stream| {
        let before = stream.clone();
        let particle = creator.borrow_mut().generate(stream, pose);
        if particle.is_none() {
            *stream = before;
        }
        particle
    });
    let Some(particle) = particle else {
        return 0;
    };
    let mut out = Vec::new();
    TRAIL.with_borrow(|trail| record(&mut out, &particle, trail));
    publish(out)
}

/// Creates a source with the defaults of ChParticleEmitter. Returns the
/// handle or `u32::MAX`.
#[no_mangle]
pub extern "C" fn factory_source() -> u32 {
    SOURCES.with_borrow_mut(|all| {
        if all.len() >= MAX_SOURCES {
            return u32::MAX;
        }
        all.push(Source::default());
        all.len() as u32 - 1
    })
}

fn source<T>(handle: u32, f: impl FnOnce(&mut Source) -> Option<T>) -> Option<T> {
    SOURCES.with_borrow_mut(|all| f(all.get_mut(handle as usize)?))
}

/// SetParticleCreator.
#[no_mangle]
pub extern "C" fn factory_source_creator(handle: u32, creator_handle: u32) -> u32 {
    let Some(creator) = creator(creator_handle) else {
        return 0;
    };
    source(handle, |s| {
        s.creator = creator;
        Some(())
    })
    .is_some() as u32
}

fn set_source(s: &mut Source, field: u32, value: f64) -> Option<()> {
    if !value.is_finite() {
        return None;
    }
    match field {
        0 => s.particles_per_second = value,
        1 => s.mass_per_second = value,
        2 => {
            whole(value.abs(), 2147483647.)?;
            s.particle_reservoir = value as i64;
        }
        3 => s.use_particle_reservoir = flag(value)?,
        4 => s.mass_reservoir = value,
        5 => s.use_mass_reservoir = flag(value)?,
        6 => s.inherit_speed = flag(value)?,
        7 => s.jitter = flag(value)?,
        8 => s.set_flow_control_mode(if flag(value)? {
            FlowMode::MassPerSecond
        } else {
            FlowMode::ParticlesPerSecond
        }),
        9 => {
            s.alignment = if flag(value)? {
                RandomAlignment::Uniform
            } else {
                RandomAlignment::Identity
            }
        }
        _ => return None,
    }
    Some(())
}

/// Sets field 0 particles per second, 1 mass per second, 2 and 3 the
/// particle reservoir and its use, 4 and 5 the mass reservoir and its use,
/// 6 inherited speed, 7 jitter, 8 flow mode (1 mass), 9 random alignment.
#[no_mangle]
pub extern "C" fn factory_source_set(handle: u32, field: u32, value: f64) -> u32 {
    source(handle, |s| set_source(s, field, value)).is_some() as u32
}

/// Sets the positions from DATA: 0 the origin, 1 a rectangle (width,
/// height), 2 a box (lengths), 3 a segment (two points) or 4 another
/// geometry, each followed by a pose, and by the compiled flag for 2 to 4.
#[no_mangle]
pub extern "C" fn factory_source_position(handle: u32, kind: u32) -> u32 {
    let position = DATA.with_borrow(|a| {
        let sizes = match kind {
            0 => return a.is_empty().then_some(RandomPosition::Origin),
            1 => 2,
            2 => 3,
            3 => 6,
            4 => 0,
            _ => return None,
        };
        if a.len() != sizes + 7 + (kind > 1) as usize || !a.iter().all(|v| v.is_finite()) {
            return None;
        }
        let frame = pose(a, sizes)?;
        let geometry = match kind {
            1 => {
                return Some(RandomPosition::Rectangle {
                    outlet: frame,
                    width: a[0],
                    height: a[1],
                })
            }
            2 => OutletGeometry::Box(Cuboid::new(vector(a, 0))?),
            3 => OutletGeometry::segment(vector(a, 0), vector(a, 3)),
            _ => OutletGeometry::Other,
        };
        let mut on = OnGeometry::default();
        on.set_geometry(geometry, frame);
        on.set_compiled(flag(a[sizes + 7])?);
        Some(RandomPosition::OnGeometry(on))
    });
    let Some(position) = position else {
        return 0;
    };
    source(handle, |s| {
        s.position = position;
        Some(())
    })
    .is_some() as u32
}

/// Sets the linear or angular velocity: 0 zero, 1 the direction in DATA or
/// 2 any direction. Kinds 1 and 2 take their modulus from the last law.
#[no_mangle]
pub extern "C" fn factory_source_velocity(handle: u32, angular: u32, kind: u32) -> u32 {
    let velocity = || {
        if kind == 0 {
            return Some(RandomVelocity::Zero);
        }
        let law = LAW.with_borrow(Clone::clone)?;
        if kind == 1 {
            let mut v = ConstantDirection::default();
            let d = DATA.with_borrow(|a| (a.len() == 3).then(|| vector(a, 0)))?;
            v.set_direction(d)?;
            v.set_modulus_distribution(law);
            return Some(RandomVelocity::ConstantDirection(v));
        }
        let mut v = AnyDirection::default();
        v.set_modulus_distribution(law);
        (kind == 2).then_some(RandomVelocity::AnyDirection(v))
    };
    if angular > 1 {
        return 0;
    }
    source(handle, |s| {
        let v = velocity()?;
        if angular == 1 {
            s.angular_velocity = v;
        } else {
            s.velocity = v;
        }
        Some(())
    })
    .is_some() as u32
}

/// Writes the flow mode, the created count and mass and both reservoirs.
#[no_mangle]
pub extern "C" fn factory_source_state(handle: u32) -> usize {
    source(handle, |s| {
        let by_mass = s.flow_control_mode() == FlowMode::MassPerSecond;
        Some(publish(vec![
            f64::from(by_mass as u8),
            s.created_particles() as f64,
            s.created_mass(),
            s.particle_reservoir as f64,
            s.mass_reservoir,
        ]))
    })
    .unwrap_or(0)
}

/// Draws one position (0), velocity (1), angular velocity (2) or alignment
/// (3) of a source.
#[no_mangle]
pub extern "C" fn factory_source_sample(handle: u32, what: u32) -> usize {
    source(handle, |s| {
        STREAM.with_borrow_mut(|stream| {
            let mut out = Vec::new();
            match what {
                0 => push_vector(&mut out, s.position.sample(stream)?),
                1 => push_vector(&mut out, s.velocity.sample(stream)?),
                2 => push_vector(&mut out, s.angular_velocity.sample(stream)?),
                3 => {
                    let q = s.alignment.sample(stream);
                    out.push(q.w);
                    push_vector(&mut out, q.vector());
                }
                _ => return None,
            }
            Some(publish(out))
        })
    })
    .unwrap_or(0)
}

/// EmitParticles with the owner in DATA: pose, velocity and angular
/// velocity. Writes 1 when the step was complete or 0 when a particle could
/// not be made or a limit was reached, the number of births and the births.
/// Returns 0 for invalid input.
#[no_mangle]
pub extern "C" fn factory_source_emit(handle: u32, dt: f64) -> usize {
    let owner = DATA.with_borrow(|a| {
        if a.len() != 13 || !a.iter().all(|v| v.is_finite()) {
            return None;
        }
        Some(MovingFrame {
            velocity: vector(a, 7),
            angular_velocity: vector(a, 10),
            ..MovingFrame::from(pose(a, 0)?)
        })
    });
    let Some(owner) = owner else {
        return 0;
    };
    if !(dt.is_finite() && dt >= 0.) {
        return 0;
    }
    SHAPE_POINTS.set(0);
    source(handle, |s| {
        if !(dt * s.particles_per_second).is_finite() || !(dt * s.mass_per_second).is_finite() {
            return None;
        }
        let trails: Rc<RefCell<Vec<Vec<usize>>>> = Rc::default();
        let keep = trails.clone();
        TRAIL.with_borrow_mut(Vec::clear);
        s.register_add_body_callback(Some(Rc::new(RefCell::new(
            move |_: &mut Particle, _: Frame, _: &Kind| {
                keep.borrow_mut().push(TRAIL.take());
            },
        ))));
        let mut births = Vec::new();
        let complete =
            STREAM.with_borrow_mut(|stream| s.emit(stream, dt, owner, &mut births).is_some());
        s.register_add_body_callback(None);
        let mut out = vec![f64::from(complete as u8), births.len() as f64];
        for (p, trail) in births.iter().zip(trails.borrow().iter()) {
            record(&mut out, p, trail);
        }
        Some(publish(out))
    })
    .unwrap_or(0)
}

/// Creates a ChParticleProcessor that does nothing. Returns the handle or
/// `u32::MAX`.
#[no_mangle]
pub extern "C" fn factory_processor() -> u32 {
    PROCESSORS.with_borrow_mut(|all| {
        if all.len() >= MAX_PROCESSORS {
            return u32::MAX;
        }
        all.push(Processor::default());
        all.len() as u32 - 1
    })
}

fn processor<T>(handle: u32, f: impl FnOnce(&mut Processor) -> Option<T>) -> Option<T> {
    PROCESSORS.with_borrow_mut(|all| f(all.get_mut(handle as usize)?))
}

fn set_trigger(p: &mut Processor, kind: u32, a: &[f64]) -> Option<()> {
    if !a.iter().all(|v| v.is_finite()) {
        return None;
    }
    let positive = |n: usize| a[..n].iter().all(|&v| v > 0.);
    match (kind, a.len()) {
        (0, 0) => p.trigger = EventTrigger::Never,
        (1, 11) if positive(3) => {
            p.trigger = EventTrigger::Box {
                lengths: vector(a, 0),
                frame: pose(a, 3)?,
                outside: flag(a[10])?,
            }
        }
        (2, 9) if positive(2) => {
            let mut gate = FlowInRectangle::new(a[0], a[1]);
            gate.frame = pose(a, 2)?;
            p.trigger = EventTrigger::FlowInRectangle(gate);
        }
        (3, 1) if a[0] > 0. => match &mut p.trigger {
            EventTrigger::FlowInRectangle(gate) => gate.margin = a[0],
            _ => return None,
        },
        (4, 3) if positive(3) => *p.box_lengths()? = vector(a, 0),
        _ => return None,
    }
    Some(())
}

/// Sets the trigger from DATA: 0 never, 1 a box (lengths, pose, outside),
/// 2 a rectangle (sizes, pose) with the default margin, or changes 3 the
/// margin of the rectangle or 4 the lengths of the box.
#[no_mangle]
pub extern "C" fn factory_processor_trigger(handle: u32, kind: u32) -> u32 {
    processor(handle, |p| DATA.with_borrow(|a| set_trigger(p, kind, a))).is_some() as u32
}

/// Sets the event, with its counters at zero: 0 nothing, 1 remove, 2 count,
/// 3 mass count, 4 mass distribution of `rows` by `columns`, at most 100
/// each.
#[no_mangle]
pub extern "C" fn factory_processor_event(
    handle: u32,
    kind: u32,
    rows: usize,
    columns: usize,
) -> u32 {
    processor(handle, |p| {
        p.event = match kind {
            0 => ProcessEvent::DoNothing,
            1 => ProcessEvent::Remove,
            2 => ProcessEvent::Count(0),
            3 => ProcessEvent::MassCount(0.),
            4 if rows <= MAX_BINS && columns <= MAX_BINS => {
                ProcessEvent::MassDistribution(MassDistribution::new(rows, columns)?)
            }
            _ => return None,
        };
        Some(())
    })
    .is_some() as u32
}

/// ProcessParticles on the bodies in DATA: identifier, position and mass
/// each. Writes the number of events and the identifiers that remain.
#[no_mangle]
pub extern "C" fn factory_processor_run(handle: u32) -> usize {
    let bodies = DATA.with_borrow(|a| {
        let (rows, []) = a.as_chunks::<5>() else {
            return None;
        };
        if rows.len() > MAX_BODIES {
            return None;
        }
        rows.iter()
            .map(|r| {
                Some(Tracked {
                    id: whole(r[0], 9007199254740991.)? as u64,
                    position: vector(r, 1),
                    mass: r[4],
                })
            })
            .collect::<Option<Vec<_>>>()
    });
    let Some(mut bodies) = bodies else {
        return 0;
    };
    processor(handle, |p| {
        let events = p.process_particles(&mut bodies)?;
        let ids = bodies.iter().map(|b| b.id as f64);
        Some(publish(std::iter::once(events as f64).chain(ids).collect()))
    })
    .unwrap_or(0)
}

/// Writes the box lengths (or zeros), the margin (or 0), whether a crossing
/// was seen, its u and v, the count, the mass, the rows and the columns and
/// the masses of the distribution by rows.
#[no_mangle]
pub extern "C" fn factory_processor_state(handle: u32) -> usize {
    processor(handle, |p| {
        let mut out = Vec::new();
        push_vector(&mut out, p.box_lengths().map_or(Vec3::ZERO, |l| *l));
        let (margin, uv) = match &p.trigger {
            EventTrigger::FlowInRectangle(g) => (g.margin, g.last_intersection_uv()),
            _ => (0., None),
        };
        out.extend([margin, f64::from(uv.is_some() as u8)]);
        out.extend(uv.unwrap_or_default());
        out.extend(match p.event {
            ProcessEvent::Count(n) => [n as f64, 0.],
            ProcessEvent::MassCount(m) => [0., m],
            _ => [0.; 2],
        });
        if let ProcessEvent::MassDistribution(bins) = &p.event {
            let [rows, columns] = bins.shape();
            out.extend([rows as f64, columns as f64]);
            for i in 0..rows * columns {
                out.push(bins.cell(i / columns, i % columns)?.mass);
            }
        } else {
            out.extend([0.; 2]);
        }
        Some(publish(out))
    })
    .unwrap_or(0)
}
