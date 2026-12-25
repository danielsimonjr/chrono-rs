//! ChCollisionSystemMulticore as an object: models that come and go, the two
//! stages of a run, ray tests with counters, debug lines and the views of a
//! shape and a model. The records are those of `collision_system`.
use super::any_geometry::output;
use super::collision::{
    system_bodies, system_count, system_family, system_hit, system_models, system_outcome,
    system_rays, system_settings, MAX_SYSTEM_VALUES,
};
use super::geometry::{DATA, INPUT};
use crate::collision::query::CollisionSystemType;
use crate::collision::ray::{ray_hit_counted, RayCounts};
use crate::collision::ray::{MAX_RAY_BIN_STEPS, MAX_RAY_SHAPE_TESTS};
use crate::collision::system::{BodyState, CollisionOutcome, CollisionSystem};
use crate::collision::ConvexShape;
use crate::math::Vec3;
use std::cell::RefCell;

/// Most memory of the result of a run with its output record, bytes. The
/// shapes, contacts, pairs and shape-bin entries reach their own limits only
/// one at a time in the 96 MiB of a page.
const MAX_RESULT_BYTES: usize = 52 << 20;

// Whether a run stays below that memory.
fn fits(shapes: usize, entries: usize, pairs: usize, contacts: usize) -> bool {
    300 * shapes + 16 * entries + 24 * pairs + 256 * contacts <= MAX_RESULT_BYTES
}

// What gives the result of a run once more.
struct Replay {
    bodies: Vec<BodyState>,
    // The family bit and mask of every shape.
    families: Vec<(i16, i16)>,
}

struct Engine {
    system: CollisionSystem,
    quirks: bool,
    bodies: Vec<BodyState>,
    // The result of the first stage, until the second takes it.
    stage: Option<CollisionOutcome>,
    outcome: Option<CollisionOutcome>,
    last: Option<Replay>,
    counts: RayCounts,
}

impl Engine {
    // The result of the last run. A run drops it, as two results at the
    // limits take more than 96 MiB; after a run without an end it is found
    // again here.
    fn restore(&mut self) {
        if let (None, Some(Replay { bodies, families })) = (&self.outcome, &self.last) {
            self.stage = None;
            let now = self.system.families();
            self.system.set_families(families);
            self.outcome = self.system.run(bodies);
            self.system.set_families(&now);
        }
    }
}

thread_local! {
    static ENGINE: RefCell<Option<Engine>> = const { RefCell::new(None) };
}

/// A new, empty system with the 13 settings of `collision_system`. False,
/// with the previous system kept, for other input.
#[no_mangle]
pub extern "C" fn multicore_collision_new(quirks: bool) -> bool {
    let system = DATA.with_borrow(|d| (d.len() == 13).then(|| system_settings(d, quirks))?);
    let ok = system.is_some();
    if let Some(system) = system {
        ENGINE.set(Some(Engine {
            system,
            quirks,
            bodies: Vec::new(),
            stage: None,
            outcome: None,
            last: None,
            counts: RayCounts::default(),
        }));
    }
    ok
}

/// Change the models. Kind 0 adds the model count and models of a
/// `collision_system` record, 1 clears (no input), 2 removes the body in
/// the input, 3 changes the family of a body: body, family bits, mask.
/// The result of the last run is dropped, except by 3 and by a call that
/// changes nothing under the C++ defects. False, with nothing changed, for
/// other input, an invalid model or a body without shapes.
#[no_mangle]
pub extern "C" fn multicore_collision_edit(kind: u32) -> bool {
    let edit = |e: &mut Engine, d: &[f64]| -> Option<()> {
        let count = e.system.shapes().len();
        match kind {
            0 if d.len() <= MAX_SYSTEM_VALUES => {
                let mut next = e.system.clone();
                let mut at = 0;
                system_models(&mut next, d, &mut at)?;
                (at == d.len()).then(|| e.system = next)?;
            }
            1 if d.is_empty() => e.system.clear(),
            2 if d.len() == 1 => {
                let body = system_count(d[0], u32::MAX as usize)?;
                e.system.remove(body).then_some(())?;
            }
            3 if d.len() == 3 => {
                let body = system_count(d[0], u32::MAX as usize)?;
                let (family, mask) = (system_family(d[1])?, system_family(d[2])?);
                e.system
                    .on_family_change(body, family, mask)
                    .then_some(())?;
            }
            _ => return None,
        }
        if e.system.shapes().len() != count {
            (e.stage, e.outcome, e.last) = (None, None, None);
        }
        Some(())
    };
    ENGINE.with_borrow_mut(|e| {
        DATA.with_borrow(|d| e.as_mut().and_then(|e| edit(e, d)))
            .is_some()
    })
}

/// One stage of a run: 0 takes the body count and bodies of a
/// `collision_system` record through the active box, AABBs and broadphase,
/// 1 finds the contacts. False, with the last result kept, for an invalid
/// record, a rejected scene or a stage out of order. Reading the last result
/// between the stages ends the run. A result with its record takes at most
/// 52 MiB: 300 bytes for a shape, 16 for a shape in a bin, 24 for a pair and
/// 256 for a contact.
#[no_mangle]
pub extern "C" fn multicore_collision_run(stage: u32) -> bool {
    let run = |e: &mut Engine| -> Option<()> {
        match stage {
            0 => {
                let bodies = DATA.with_borrow(|d| {
                    let mut at = 0;
                    let bodies = system_bodies(d, &mut at)?;
                    (at == d.len() && e.system.takes(&bodies)).then_some(bodies)
                })?;
                (e.stage, e.outcome) = (None, None);
                let stage = e.system.run_broadphase(&bodies, None)?;
                let used = stage.grid.as_ref();
                let (entries, pairs) = used.map_or((0, 0), |g| (g.entries.len(), g.pairs.len()));
                fits(e.system.shapes().len(), entries, pairs, 0).then_some(())?;
                e.stage = Some(stage);
                e.bodies = bodies;
            }
            1 => {
                let stage = e.stage.take()?;
                let out = e.system.run_narrowphase(&e.bodies, stage)?;
                let used = out.grid.as_ref();
                let (entries, pairs) = used.map_or((0, 0), |g| (g.entries.len(), g.pairs.len()));
                let shapes = e.system.shapes().len();
                fits(shapes, entries, pairs, out.contacts.len()).then_some(())?;
                e.outcome = Some(out);
                e.last = Some(Replay {
                    bodies: std::mem::take(&mut e.bodies),
                    families: e.system.families(),
                });
            }
            _ => return None,
        }
        Some(())
    };
    ENGINE.with_borrow_mut(|e| e.as_mut().and_then(run).is_some())
}

fn flat(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn sizes(shape: &ConvexShape, o: &mut Vec<f64>) {
    match shape {
        ConvexShape::Sphere { radius } => o.push(*radius),
        ConvexShape::Ellipsoid { semi_axes: b } | ConvexShape::Box { half: b } => {
            o.extend(flat(*b))
        }
        ConvexShape::RoundedBox { half, sweep } => {
            o.extend(flat(*half));
            o.push(*sweep);
        }
        ConvexShape::Capsule {
            radius,
            half_length: h,
        }
        | ConvexShape::Cylinder {
            radius,
            half_length: h,
        }
        | ConvexShape::Cone {
            radius,
            half_height: h,
        } => o.extend([*radius, *h]),
        ConvexShape::RoundedCylinder {
            radius,
            half_length,
            sweep,
        } => o.extend([*radius, *half_length, *sweep]),
        ConvexShape::ConvexHull(p) => o.extend(p.iter().copied().flat_map(flat)),
        ConvexShape::Triangle(p) => o.extend(p.iter().copied().flat_map(flat)),
        ConvexShape::Tetrahedron(p) => o.extend(p.iter().copied().flat_map(flat)),
        ConvexShape::Other => {}
    }
}

/// Read the system or its last run into DATA. Kinds: 0 the output of
/// `collision_system` without rays; 1 the shape `index`: type, size,
/// position, quaternion and the sizes; 2 the lines of Visualize for the
/// flags `index` and the normal scale `scale` (from, to, color); 3 the
/// active box: flag and corners; 4 the box of the model of body `index`; 5
/// the rays in DATA (count, then start and end of each): the bins visited
/// and shapes tested by all rays so far, then 11 values per ray as in
/// `collision_system`. Returns the number of values, or -1 with DATA
/// unchanged without a run (except 3), for a rejected argument and for more
/// rays than `ray_hits` takes.
#[no_mangle]
pub extern "C" fn multicore_collision_read(kind: u32, index: u32, scale: f64) -> i32 {
    let index = index as usize;
    // The input is dropped before a long result takes its memory.
    let read = |e: &mut Engine, data: &mut Vec<f64>| -> Option<Vec<f64>> {
        if kind == 3 {
            let (lo, hi) = e.system.active_box().unwrap_or_default();
            let on = f64::from(u8::from(e.system.active_box().is_some()));
            return Some([[on].as_slice(), &flat(lo), &flat(hi)].concat());
        }
        e.restore();
        let out = e.outcome.as_ref()?;
        match kind {
            0 => {
                *data = Vec::new();
                Some(system_outcome(out, 0))
            }
            1 => {
                let view = e.system.shape_view(index, out)?;
                let (p, q) = (view.position, view.rotation);
                let mut o = vec![
                    f64::from(e.system.shapes()[index].kind as u32),
                    e.system.shape_size(index)? as f64,
                ];
                o.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
                sizes(&view.shape, &mut o);
                Some(o)
            }
            2 => {
                let lines = e.system.visualize(out, u8::try_from(index).ok()?, scale)?;
                *data = Vec::new();
                let mut o = Vec::with_capacity(9 * lines.len());
                o.extend(
                    lines
                        .iter()
                        .flat_map(|l| [l.from, l.to, l.color])
                        .flat_map(flat),
                );
                Some(o)
            }
            4 => {
                let (lo, hi) = e.system.model_box(index, out)?;
                Some([flat(lo), flat(hi)].concat())
            }
            5 => {
                let rays = system_rays(data, 0)?;
                let n = rays.len() as u64;
                let (bins, entries) = out.grid.as_ref().map_or((0, 0), |g| {
                    (
                        g.bins_per_axis.iter().map(|&b| u64::from(b)).sum::<u64>(),
                        g.entries.len() as u64,
                    )
                });
                if n * bins > MAX_RAY_BIN_STEPS || n * entries > MAX_RAY_SHAPE_TESTS {
                    return None;
                }
                let mut o = Vec::with_capacity(2 + 11 * rays.len());
                o.extend([0.; 2]);
                for (start, end) in rays {
                    let hit = ray_hit_counted(&e.system, out, start, end, e.quirks, &mut e.counts);
                    o.extend(system_hit(hit));
                }
                (o[0], o[1]) = (e.counts.bins as f64, e.counts.shapes as f64);
                Some(o)
            }
            _ => None,
        }
    };
    ENGINE.with_borrow_mut(|e| {
        DATA.with_borrow_mut(|d| match e.as_mut().and_then(|e| read(e, d)) {
            Some(o) => {
                *d = o;
                d.len() as i32
            }
            None => -1,
        })
    })
}

/// The archive of a collision system class: kind 0 ChCollisionSystemBullet
/// or 1 ChCollisionSystemMulticore written to the byte buffer, with its
/// length as the result; kind 2 reads the archive in the byte input and
/// returns 0 or 1 for its class. -1 for another kind or other text.
#[no_mangle]
pub extern "C" fn collision_system_archive(kind: u32) -> i32 {
    let kind = match kind {
        0 => CollisionSystemType::Bullet,
        1 => CollisionSystemType::Multicore,
        2 => {
            let read = INPUT
                .with_borrow(|b| CollisionSystemType::from_archive(std::str::from_utf8(b).ok()?));
            return read.map_or(-1, |k| k as i32);
        }
        _ => return -1,
    };
    output(kind.to_archive()) as i32
}
