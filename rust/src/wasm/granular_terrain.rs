//! GranularTerrain (GranularTerrain.h): one container of spheres with its
//! system per module instance. Results go to the shared output buffer.
use super::geometry::{index, DATA, INPUT};
use crate::joints::Solver;
use crate::math::Vec3;
use crate::physics::{
    Body, ContactCompliance, ContactResistance, HertzMaterial, Nsc, Smc, SmcMaterial, System,
};
use crate::terrain::{GranularMaterial, GranularTerrain};
use std::cell::RefCell;

struct State {
    system: System,
    terrain: GranularTerrain,
    extra: usize,
}

thread_local! {
    static GRANULAR: RefCell<Option<State>> = const { RefCell::new(None) };
}

/// Most bodies of [granular_terrain_add_body].
const MAX_EXTRA_BODIES: usize = 256;

fn output(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

fn with<T>(f: impl FnOnce(&mut State) -> Option<T>) -> Option<T> {
    GRANULAR.with_borrow_mut(|s| s.as_mut().and_then(f))
}

fn holds(f: impl FnOnce(&mut State) -> bool) -> bool {
    with(|s| Some(f(s))) == Some(true)
}

fn flag(on: bool) -> f64 {
    f64::from(u8::from(on))
}

/// A system with the ground body: ChSystemSMC (Hertz) or ChSystemNSC (PSOR
/// with 50 sweeps), each with its defaults.
#[no_mangle]
pub extern "C" fn granular_terrain_new(smc: bool, gx: f64, gy: f64, gz: f64) -> bool {
    let gravity = Vec3::new(gx, gy, gz);
    if !gravity.is_finite() {
        return false;
    }
    let mut system = System::new(gravity);
    let ok = if smc {
        system.set_smc(Some(Smc::default()))
    } else {
        system.joint_solver = Solver::ChronoPsor;
        system.set_nsc(Some(Nsc::default()))
    };
    if ok {
        let terrain = GranularTerrain::new(&mut system);
        GRANULAR.set(Some(State {
            system,
            terrain,
            extra: 0,
        }));
    }
    ok
}

#[no_mangle]
pub extern "C" fn granular_terrain_options(
    visualization: bool,
    verbose: bool,
    compiled_quirks: bool,
) -> bool {
    holds(|s| {
        s.terrain.set_visualization(visualization);
        s.terrain.set_verbose(verbose);
        s.terrain.set_compiled_quirks(compiled_quirks);
        true
    })
}

/// SetContactMaterial from the 18 input numbers in the order of
/// [granular_terrain_material].
#[no_mangle]
pub extern "C" fn granular_terrain_set_material() -> bool {
    let Some(v) = DATA.with_borrow(|d| <[f64; 18]>::try_from(&d[..]).ok()) else {
        return false;
    };
    let material = GranularMaterial {
        friction: v[0] as f32,
        restitution: v[1] as f32,
        resistance: ContactResistance {
            rolling: v[2],
            spinning: v[3],
        },
        compliance: ContactCompliance {
            normal: v[4],
            tangential: v[5],
            rolling: v[6],
            spinning: v[7],
            damping: v[8],
        },
        cohesion_impulse: v[9],
        hertz: HertzMaterial {
            young: v[10],
            poisson: v[11],
        },
        smc: SmcMaterial {
            kn: v[12],
            kt: v[13],
            gn: v[14],
            gt: v[15],
            adhesion: v[16],
            adhesion_dmt: v[17],
        },
    };
    holds(|s| s.terrain.set_contact_material(&mut s.system, material))
}

/// GetContactMaterial: 18 numbers.
#[no_mangle]
pub extern "C" fn granular_terrain_material() -> usize {
    let values = with(|s| {
        let m = s.terrain.contact_material();
        Some([
            f64::from(m.friction),
            f64::from(m.restitution),
            m.resistance.rolling,
            m.resistance.spinning,
            m.compliance.normal,
            m.compliance.tangential,
            m.compliance.rolling,
            m.compliance.spinning,
            m.compliance.damping,
            m.cohesion_impulse,
            m.hertz.young,
            m.hertz.poisson,
            m.smc.kn,
            m.smc.kt,
            m.smc.gn,
            m.smc.gt,
            m.smc.adhesion,
            m.smc.adhesion_dmt,
        ])
    });
    values.map_or(0, output)
}

/// SetCollisionEnvelope.
#[no_mangle]
pub extern "C" fn granular_terrain_set_envelope(envelope: f64) -> bool {
    holds(|s| s.terrain.set_collision_envelope(envelope))
}

/// SetMinNumParticles.
#[no_mangle]
pub extern "C" fn granular_terrain_set_min_particles(count: u32) -> bool {
    holds(|s| s.terrain.set_min_particles(count as usize))
}

/// EnableRoughSurface.
#[no_mangle]
pub extern "C" fn granular_terrain_rough(nx: u32, ny: u32) -> bool {
    holds(|s| s.terrain.set_rough_surface(nx, ny))
}

/// EnableMovingPatch.
#[no_mangle]
pub extern "C" fn granular_terrain_moving_patch(
    body: u32,
    buffer: f64,
    shift: f64,
    vx: f64,
    vy: f64,
    vz: f64,
) -> bool {
    holds(|s| {
        let velocity = Vec3::new(vx, vy, vz);
        s.terrain
            .set_moving_patch(&s.system, body as usize, buffer, shift, velocity)
    })
}

// Layers of given points: the number of points of each, then their x and y.
fn given(numbers: Vec<f64>) -> impl FnMut(Vec3, Vec3, f64) -> Option<Vec<Vec3>> {
    let mut next = 0;
    move |center, _, _| {
        let count = index(*numbers.get(next)?)?;
        let start = next + 1;
        let end = start.checked_add(count.checked_mul(2)?)?;
        let layer = numbers.get(start..end)?;
        next = end;
        let points = layer.as_chunks::<2>().0;
        Some(
            points
                .iter()
                .map(|p| Vec3::new(p[0], p[1], center.z))
                .collect(),
        )
    }
}

/// Initialize(center, length, width, layers, radius, density, velocity), with
/// the layers of the input numbers when `points`; the number of particles, or
/// 0 when refused.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn granular_terrain_initialize(
    cx: f64,
    cy: f64,
    cz: f64,
    length: f64,
    width: f64,
    layers: u32,
    radius: f64,
    density: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    points: bool,
) -> u32 {
    let (center, velocity) = (Vec3::new(cx, cy, cz), Vec3::new(vx, vy, vz));
    with(|s| {
        let (t, w) = (&mut s.terrain, &mut s.system);
        let ok = if points {
            let mut sample = given(DATA.take());
            t.initialize_with(
                w,
                center,
                length,
                width,
                layers,
                radius,
                density,
                velocity,
                &mut sample,
            )
        } else {
            t.initialize(w, center, length, width, layers, radius, density, velocity)
        };
        ok.then(|| t.particle_count() as u32)
    })
    .unwrap_or(0)
}

/// Synchronize at the time of the system, with the layers of the input
/// numbers when `points`: 1 when the patch moved, 0 when not, -1 (unchanged)
/// when refused.
#[no_mangle]
pub extern "C" fn granular_terrain_synchronize(points: bool) -> i32 {
    with(|s| {
        let time = s.system.time();
        if points {
            let mut sample = given(DATA.take());
            s.terrain.synchronize_with(&mut s.system, time, &mut sample)
        } else {
            s.terrain.synchronize(&mut s.system, time)
        }
    })
    .map_or(-1, i32::from)
}

/// One step with the boundary contacts; false (unchanged) when it fails.
#[no_mangle]
pub extern "C" fn granular_terrain_step(dt: f64) -> bool {
    holds(|s| s.terrain.step(&mut s.system, dt).is_ok())
}

/// A sphere, or a body without collision shape when `radius` is 0, with the
/// contact material of the terrain. Returns its index, 0 when refused.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn granular_terrain_add_body(
    mass: f64,
    inertia: f64,
    radius: f64,
    tag: i32,
    x: f64,
    y: f64,
    z: f64,
    vx: f64,
    vy: f64,
    vz: f64,
) -> u32 {
    let velocity = Vec3::new(vx, vy, vz);
    let ok = |v: f64| v.is_finite() && v > 0.;
    if !(ok(inertia) && (radius == 0. || ok(radius)) && velocity.is_finite()) {
        return 0;
    }
    with(|s| {
        if s.extra == MAX_EXTRA_BODIES {
            return None;
        }
        let mut body = Body::new(mass, Vec3::new(x, y, z)).ok()?;
        body.inertia = Vec3::new(inertia, inertia, inertia);
        body.radius = radius;
        body.velocity = velocity;
        body.set_tag(tag);
        let m = s.terrain.contact_material();
        body.material.friction = Some(f64::from(m.friction));
        body.material.restitution = Some(f64::from(m.restitution));
        body.resistance = m.resistance;
        body.compliance = m.compliance;
        body.cohesion_impulse = m.cohesion_impulse;
        body.hertz_material = m.hertz;
        body.smc_material = m.smc;
        s.extra += 1;
        Some(s.system.add_body(body) as u32)
    })
    .unwrap_or(0)
}

/// The position and velocity of a body other than the ground.
#[no_mangle]
pub extern "C" fn granular_terrain_set_body(
    body: u32,
    x: f64,
    y: f64,
    z: f64,
    vx: f64,
    vy: f64,
    vz: f64,
) -> bool {
    let (p, v) = (Vec3::new(x, y, z), Vec3::new(vx, vy, vz));
    holds(|s| {
        let ground = s.terrain.ground_body();
        match s.system.body_mut(body as usize) {
            Some(b) if body as usize != ground && p.is_finite() && v.is_finite() => {
                b.position = p;
                b.velocity = v;
                true
            }
            _ => false,
        }
    })
}

/// 17 numbers per body: tag, fixed flag, position, velocity, rotation
/// (w, x, y, z), angular velocity in world axes, mass and moment of inertia
/// about X.
#[no_mangle]
pub extern "C" fn granular_terrain_bodies() -> usize {
    let values = with(|s| {
        let mut v = Vec::with_capacity(17 * s.system.bodies().len());
        for b in s.system.bodies() {
            let (p, u, q, w) = (b.position, b.velocity, b.orientation, b.angular_velocity);
            v.extend([f64::from(b.tag()), flag(b.fixed), p.x, p.y, p.z]);
            v.extend([u.x, u.y, u.z, q.w, q.x, q.y, q.z, w.x, w.y, w.z]);
            v.extend([b.mass(), b.inertia.x]);
        }
        Some(v)
    });
    values.map_or(0, output)
}

/// 13 numbers: front, rear, left, right, bottom (NaN before Initialize),
/// number of particles, envelope (NaN), whether the patch moved, ground body,
/// first particle, visualization and quirk flags, time.
#[no_mangle]
pub extern "C" fn granular_terrain_info() -> usize {
    let values = with(|s| {
        let t = &s.terrain;
        Some([
            t.patch_front(),
            t.patch_rear(),
            t.patch_left(),
            t.patch_right(),
            t.patch_bottom(),
            t.particle_count() as f64,
            t.collision_envelope().unwrap_or(f64::NAN),
            flag(t.patch_moved()),
            t.ground_body() as f64,
            t.particle_bodies().start as f64,
            flag(t.visualization()),
            flag(t.compiled_quirks()),
            s.system.time(),
        ])
    });
    values.map_or(0, output)
}

/// GetPoint, GetHeight, GetNormal and GetCoefficientFriction: 8 numbers.
#[no_mangle]
pub extern "C" fn granular_terrain_query(x: f64, y: f64, z: f64) -> usize {
    let loc = Vec3::new(x, y, z);
    let values = with(|s| {
        let (t, w) = (&s.terrain, &s.system);
        let (p, n) = (t.point(w, loc), t.normal(loc));
        let friction = f64::from(t.coefficient_friction(loc));
        Some([p.x, p.y, p.z, t.height(w, loc), n.x, n.y, n.z, friction])
    });
    values.map_or(0, output)
}

/// The boundary contacts at the present positions: the number of contacts,
/// then the body, normal, point on the ground, point on the body, distance
/// and effective radius of each.
#[no_mangle]
pub extern "C" fn granular_terrain_contacts() -> usize {
    let values = with(|s| {
        let hits = s.terrain.boundary_contacts(&s.system);
        let mut v = Vec::with_capacity(1 + 12 * hits.len());
        v.push(hits.len() as f64);
        for h in &hits {
            let c = &h.contact;
            v.push(h.b as f64);
            for p in [c.normal, c.point_a, c.point_b] {
                v.extend([p.x, p.y, p.z]);
            }
            v.extend([c.depth, c.effective_radius]);
        }
        Some(v)
    });
    values.map_or(0, output)
}

/// The visual shapes of the ground body in its frame: the radius of the fixed
/// spheres, a flag and the centre and lengths of the box of the boundaries,
/// then the centres of the spheres.
#[no_mangle]
pub extern "C" fn granular_terrain_shapes() -> usize {
    let values = with(|s| {
        let (centers, radius) = s.terrain.fixed_spheres();
        let shape = s.terrain.boundary_box();
        let (c, l) = shape.unwrap_or_default();
        let mut v = vec![radius, flag(shape.is_some()), c.x, c.y, c.z, l.x, l.y, l.z];
        v.extend(centers.iter().flat_map(|c| [c.x, c.y, c.z]));
        Some(v)
    });
    values.map_or(0, output)
}

/// The verbose lines since the last call to the input buffer, each with a
/// line end; their length in bytes.
#[no_mangle]
pub extern "C" fn granular_terrain_messages() -> usize {
    let text = with(|s| {
        let mut text = String::new();
        for line in s.terrain.take_messages() {
            text.push_str(&line);
            text.push('\n');
        }
        Some(text)
    })
    .unwrap_or_default();
    let n = text.len();
    INPUT.set(text.into_bytes());
    n
}
