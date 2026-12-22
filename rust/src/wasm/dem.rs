use super::geometry::{DATA, INPUT};
use crate::{
    dem::{
        device::{largest_transfer, Batch, DeviceError, Setup},
        Cone, Cylinder, Dem, Friction, Integrator, Material, Mesh, Plane, Sphere, MAX_MESH_FACES,
        MAX_MESH_VERTICES,
    },
    math::{f32_from_bytes, f32_to_bytes, Frame, Quat, Vec3},
    surface::TriangleMesh,
};
use std::{cell::RefCell, sync::Arc};
thread_local! {
    pub(super) static SYSTEM:RefCell<Option<Dem>>=const{RefCell::new(None)};
    // The batch that the GPU works on.
    static BATCH: RefCell<Option<Batch>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn dem_init(
    r: f64,
    m: f64,
    k: f64,
    c: f64,
    gx: f64,
    gy: f64,
    gz: f64,
    x0: f64,
    y0: f64,
    z0: f64,
    x1: f64,
    y1: f64,
    z1: f64,
) -> bool {
    let Some(sim) = Dem::new(
        r,
        m,
        k,
        c,
        Vec3::new(gx, gy, gz),
        Vec3::new(x0, y0, z0),
        Vec3::new(x1, y1, z1),
    ) else {
        return false;
    };
    SYSTEM.with(|s| s.replace(Some(sim)));
    true
}

#[no_mangle]
pub extern "C" fn dem_set_integrator(code: u32) -> bool {
    let Some(method) = u8::try_from(code)
        .ok()
        .and_then(|value| Integrator::try_from(value).ok())
    else {
        return false;
    };
    SYSTEM.with_borrow_mut(|slot| {
        let Some(sim) = slot else { return false };
        sim.set_integrator(method);
        true
    })
}

#[no_mangle]
pub extern "C" fn dem_integrator() -> i32 {
    SYSTEM.with_borrow(|slot| slot.as_ref().map_or(-1, |sim| sim.integrator() as i32))
}

#[no_mangle]
pub extern "C" fn dem_add(x: f64, y: f64, z: f64, u: f64, v: f64, w: f64) -> bool {
    SYSTEM.with_borrow_mut(|s| {
        s.as_mut()
            .and_then(|sim| sim.add_particle(Vec3::new(x, y, z), Vec3::new(u, v, w)))
            .is_some()
    })
}

#[no_mangle]
pub extern "C" fn dem_set_fixed(id: usize, flag: u32) -> bool {
    flag <= 1
        && SYSTEM.with_borrow_mut(|slot| {
            slot.as_mut()
                .is_some_and(|sim| sim.set_fixed(id, flag == 1))
        })
}

#[no_mangle]
pub extern "C" fn dem_is_fixed(id: usize) -> i32 {
    SYSTEM.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|sim| sim.is_fixed(id))
            .map_or(-1, i32::from)
    })
}

#[no_mangle]
pub extern "C" fn dem_add_plane(
    x: f64,
    y: f64,
    z: f64,
    nx: f64,
    ny: f64,
    nz: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    spin: f64,
) -> i32 {
    let plane = Plane {
        position: Vec3::new(x, y, z),
        normal: Vec3::new(nx, ny, nz),
        velocity: Vec3::new(vx, vy, vz),
        spin,
    };
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .and_then(|sim| sim.add_plane(plane))
            .map_or(-1, |id| id as i32)
    })
}

#[no_mangle]
pub extern "C" fn dem_plane_count() -> usize {
    SYSTEM.with_borrow(|slot| slot.as_ref().map_or(0, |sim| sim.planes().len()))
}

// Prescribed boundaries report their moving origin, geometry, translational
// velocity, optional axial spin and the reaction from the last accepted step.
fn boundary<const N: usize>(
    origin: Vec3,
    geometry: [f64; N],
    velocity: Vec3,
    spin: Option<f64>,
    force: Vec3,
) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([origin.x, origin.y, origin.z]);
        out.extend(geometry);
        out.extend([velocity.x, velocity.y, velocity.z]);
        out.extend(spin);
        out.extend([force.x, force.y, force.z]);
        out.len()
    })
}

/// Position, unit inward normal, velocity, spin and last accepted reaction.
#[no_mangle]
pub extern "C" fn dem_plane(id: usize) -> usize {
    SYSTEM.with_borrow(|slot| {
        let Some(sim) = slot else { return 0 };
        let Some(plane) = sim.planes().get(id) else {
            return 0;
        };
        let n = plane.normal;
        boundary(
            plane.position,
            [n.x, n.y, n.z],
            plane.velocity,
            Some(plane.spin),
            sim.plane_forces()[id],
        )
    })
}

#[no_mangle]
pub extern "C" fn dem_add_cylinder(
    x: f64,
    y: f64,
    z: f64,
    radius: f64,
    outward: u32,
    vx: f64,
    vy: f64,
    vz: f64,
    spin: f64,
) -> i32 {
    if outward > 1 {
        return -1;
    }
    let cylinder = Cylinder {
        center: Vec3::new(x, y, z),
        radius,
        outward: outward == 1,
        velocity: Vec3::new(vx, vy, vz),
        spin,
    };
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .and_then(|sim| sim.add_cylinder(cylinder))
            .map_or(-1, |id| id as i32)
    })
}

#[no_mangle]
pub extern "C" fn dem_cylinder_count() -> usize {
    SYSTEM.with_borrow(|slot| slot.as_ref().map_or(0, |sim| sim.cylinders().len()))
}

#[no_mangle]
pub extern "C" fn dem_cylinder(id: usize) -> usize {
    SYSTEM.with_borrow(|slot| {
        let Some(sim) = slot else { return 0 };
        let Some(c) = sim.cylinders().get(id) else {
            return 0;
        };
        boundary(
            c.center,
            [c.radius, f64::from(c.outward)],
            c.velocity,
            Some(c.spin),
            sim.cylinder_forces()[id],
        )
    })
}

#[no_mangle]
pub extern "C" fn dem_add_cone(
    x: f64,
    y: f64,
    z: f64,
    slope: f64,
    hmin: f64,
    hmax: f64,
    outward: u32,
    vx: f64,
    vy: f64,
    vz: f64,
) -> i32 {
    if outward > 1 {
        return -1;
    }
    let cone = Cone {
        tip: Vec3::new(x, y, z),
        slope,
        hmin,
        hmax,
        outward: outward == 1,
        velocity: Vec3::new(vx, vy, vz),
    };
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .and_then(|sim| sim.add_cone(cone))
            .map_or(-1, |id| id as i32)
    })
}

#[no_mangle]
pub extern "C" fn dem_cone_count() -> usize {
    SYSTEM.with_borrow(|slot| slot.as_ref().map_or(0, |sim| sim.cones().len()))
}

#[no_mangle]
pub extern "C" fn dem_cone(id: usize) -> usize {
    SYSTEM.with_borrow(|slot| {
        let Some(sim) = slot else { return 0 };
        let Some(c) = sim.cones().get(id) else {
            return 0;
        };
        boundary(
            c.tip,
            [c.slope, c.hmin, c.hmax, f64::from(c.outward)],
            c.velocity,
            None,
            sim.cone_forces()[id],
        )
    })
}

#[no_mangle]
pub extern "C" fn dem_add_sphere(
    x: f64,
    y: f64,
    z: f64,
    radius: f64,
    mass: f64,
    outward: u32,
    fixed: u32,
    vx: f64,
    vy: f64,
    vz: f64,
    wx: f64,
    wy: f64,
    wz: f64,
) -> i32 {
    if outward > 1 || fixed > 1 {
        return -1;
    }
    let sphere = Sphere {
        center: Vec3::new(x, y, z),
        radius,
        mass,
        outward: outward == 1,
        fixed: fixed == 1,
        velocity: Vec3::new(vx, vy, vz),
        angular_velocity: Vec3::new(wx, wy, wz),
    };
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .and_then(|sim| sim.add_sphere(sphere))
            .map_or(-1, |id| id as i32)
    })
}

#[no_mangle]
pub extern "C" fn dem_sphere_count() -> usize {
    SYSTEM.with_borrow(|slot| slot.as_ref().map_or(0, |sim| sim.spheres().len()))
}

/// Sphere geometry and flags, linear and angular velocity, force and torque.
#[no_mangle]
pub extern "C" fn dem_sphere(id: usize) -> usize {
    SYSTEM.with_borrow(|slot| {
        let Some(sim) = slot else { return 0 };
        let Some(s) = sim.spheres().get(id) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([s.center.x, s.center.y, s.center.z, s.radius, s.mass]);
            out.extend([f64::from(s.outward), f64::from(s.fixed)]);
            for v in [
                s.velocity,
                s.angular_velocity,
                sim.sphere_forces()[id],
                sim.sphere_torques()[id],
            ] {
                out.extend([v.x, v.y, v.z]);
            }
            out.len()
        })
    })
}

fn mesh_motion(data: &[f64; 13]) -> (Frame, Vec3, Vec3) {
    let &[x, y, z, w, i, j, k, vx, vy, vz, wx, wy, wz] = data;
    // Preserve the supplied quaternion for validation before normalization.
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(w, i, j, k),
    };
    (frame, Vec3::new(vx, vy, vz), Vec3::new(wx, wy, wz))
}

// mesh_values contains motion, local XYZ triples and zero-based index triples.
fn read_mesh(data: &[f64], nv: usize, nt: usize, mass: f64) -> Option<Mesh> {
    if !(3..=MAX_MESH_VERTICES).contains(&nv) || !(1..=MAX_MESH_FACES).contains(&nt) {
        return None;
    }
    let (motion, geometry) = data.split_first_chunk()?;
    let (frame, velocity, angular_velocity) = mesh_motion(motion);
    let (xyz, indices) = geometry.split_at_checked(3 * nv)?;
    if indices.len() != 3 * nt || indices.iter().any(|&i| i as usize as f64 != i) {
        return None;
    }
    let vertices = xyz
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[x, y, z]| Vec3::new(x, y, z))
        .collect();
    let faces = indices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|face| face.map(|i| i as usize))
        .collect();
    Some(Mesh {
        surface: Arc::new(TriangleMesh::new(vertices, faces).ok()?),
        mass,
        frame,
        velocity,
        angular_velocity,
    })
}

#[no_mangle]
pub extern "C" fn dem_add_mesh(nv: usize, nt: usize, mass: f64) -> i32 {
    let Some(mesh) = DATA.with_borrow(|data| read_mesh(data, nv, nt, mass)) else {
        return -1;
    };
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .and_then(|sim| sim.add_mesh(mesh))
            .map_or(-1, |id| id as i32)
    })
}

#[no_mangle]
pub extern "C" fn dem_set_mesh_motion(id: usize) -> bool {
    DATA.with_borrow(|data| {
        let Ok(motion) = data.as_slice().try_into() else {
            return false;
        };
        let (frame, velocity, angular_velocity) = mesh_motion(motion);
        SYSTEM.with_borrow_mut(|slot| {
            slot.as_mut()
                .is_some_and(|sim| sim.set_mesh_motion(id, frame, velocity, angular_velocity))
        })
    })
}

#[no_mangle]
pub extern "C" fn dem_mesh_count() -> usize {
    SYSTEM.with_borrow(|slot| slot.as_ref().map_or(0, |sim| sim.meshes().len()))
}

#[no_mangle]
pub extern "C" fn dem_kinetic_energy() -> f64 {
    SYSTEM.with_borrow(|slot| {
        slot.as_ref()
            .and_then(Dem::particles_kinetic_energy)
            .unwrap_or(f64::NAN)
    })
}

/// Lowest and highest grain centre along an axis: returns 2, or 0 without
/// grains or for an axis above 2.
#[no_mangle]
pub extern "C" fn dem_particle_range(axis: usize) -> usize {
    let Some(range) = SYSTEM.with_borrow(|slot| slot.as_ref()?.particle_range(axis)) else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(range);
        out.len()
    })
}

/// Touching grain pairs of the last step.
#[no_mangle]
pub extern "C" fn dem_contact_count() -> i64 {
    SYSTEM.with_borrow(|slot| slot.as_ref().map_or(-1, |sim| sim.contact_count() as i64))
}

/// Grains at or above a coordinate along an axis, or -1.
#[no_mangle]
pub extern "C" fn dem_count_at_or_above(axis: usize, value: f64) -> i64 {
    SYSTEM.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|sim| sim.count_at_or_above(axis, value))
            .map_or(-1, |n| n as i64)
    })
}

// Return the number of eight-field contact records. Empty is valid.
#[no_mangle]
pub extern "C" fn dem_mesh_contacts(particle: usize, mesh: usize) -> i32 {
    let Some(hits) = SYSTEM.with_borrow(|slot| slot.as_ref()?.mesh_contacts(particle, mesh)) else {
        return -1;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        for hit in &hits {
            let (p, n) = (hit.point, hit.normal);
            out.extend([hit.face as f64, hit.overlap, p.x, p.y, p.z, n.x, n.y, n.z]);
        }
    });
    hits.len() as i32
}

/// Mass, vertex and triangle counts, motion, force and moment about the frame origin.
#[no_mangle]
pub extern "C" fn dem_mesh(id: usize) -> usize {
    SYSTEM.with_borrow(|slot| {
        let Some(sim) = slot else { return 0 };
        let Some(mesh) = sim.meshes().get(id) else {
            return 0;
        };
        let Frame {
            position: p,
            rotation: q,
        } = mesh.frame;
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                mesh.mass,
                mesh.surface.vertices().len() as f64,
                mesh.surface.faces().len() as f64,
            ]);
            out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            for v in [
                mesh.velocity,
                mesh.angular_velocity,
                sim.mesh_forces()[id],
                sim.mesh_torques()[id],
            ] {
                out.extend([v.x, v.y, v.z]);
            }
            out.len()
        })
    })
}

/// Configure both contact types and share the six derived material
/// parameters with the WebGPU backend through the common output buffer.
#[no_mangle]
pub extern "C" fn dem_material(
    young: f64,
    poisson: f64,
    restitution: f64,
    wall_young: f64,
    wall_poisson: f64,
    wall_restitution: f64,
    coefficient: f64,
) -> usize {
    let sphere = Material {
        young,
        poisson,
        restitution,
    };
    let wall = Material {
        young: wall_young,
        poisson: wall_poisson,
        restitution: wall_restitution,
    };
    SYSTEM.with_borrow_mut(|slot| {
        let Some(sim) = slot else {
            return 0;
        };
        if !sim.set_materials(sphere, wall, coefficient) {
            return 0;
        }
        let Some(params) = sim.material_parameters() else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend(params);
            out.len()
        })
    })
}

// Keep the original single-step entry point for existing Wasm callers.
#[no_mangle]
pub extern "C" fn dem_friction(coefficient: f64, stiffness: f64, damping: f64) -> bool {
    set_friction(coefficient, stiffness, damping, Dem::set_friction)
}

#[no_mangle]
pub extern "C" fn dem_multi_friction(coefficient: f64, stiffness: f64, damping: f64) -> bool {
    set_friction(
        coefficient,
        stiffness,
        damping,
        Dem::set_multi_step_friction,
    )
}

fn set_friction(
    coefficient: f64,
    stiffness: f64,
    damping: f64,
    apply: fn(&mut Dem, Friction) -> bool,
) -> bool {
    let friction = Friction {
        coefficient,
        stiffness,
        damping,
    };
    SYSTEM.with_borrow_mut(|slot| slot.as_mut().is_some_and(|sim| apply(sim, friction)))
}

#[no_mangle]
pub extern "C" fn dem_attraction(cohesion_ratio: f64, adhesion_ratio: f64) -> bool {
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|sim| sim.set_attraction(cohesion_ratio, adhesion_ratio))
    })
}

#[no_mangle]
pub extern "C" fn dem_rolling(pair: f64, wall: f64) -> bool {
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|sim| sim.set_rolling_resistance(pair, wall))
    })
}

#[no_mangle]
pub extern "C" fn dem_mesh_rolling(coefficient: f64) -> bool {
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|sim| sim.set_mesh_rolling_resistance(Some(coefficient)))
    })
}

#[no_mangle]
pub extern "C" fn dem_set_spin(id: usize, x: f64, y: f64, z: f64) -> bool {
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|sim| sim.set_angular_velocity(id, Vec3::new(x, y, z)))
    })
}

// Keep each particle's six-value snapshot layout stable for existing callers.
#[no_mangle]
pub extern "C" fn dem_spin(id: usize) -> usize {
    let Some(spin) = SYSTEM.with_borrow(|slot| slot.as_ref()?.angular_velocity(id)) else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([spin.x, spin.y, spin.z]);
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn dem_run(dt: f64, count: usize) -> usize {
    SYSTEM.with_borrow_mut(|s| {
        let Some(sim) = s else { return 0 };
        match count {
            1 => {
                if sim.step(dt).is_err() {
                    return 0;
                }
            }
            2..=4096 => {
                // Commit only if the complete batch succeeds.
                let mut next = sim.clone();
                for _ in 0..count {
                    if next.step(dt).is_err() {
                        return 0;
                    }
                }
                *sim = next;
            }
            _ => return 0,
        }
        export_particles(sim)
    })
}

// Leave the text of a refusal in checkpoint_buffer. Return its negative size.
fn refuse(error: DeviceError) -> i32 {
    let text = error.to_string().into_bytes();
    let len = text.len();
    INPUT.with(|input| input.replace(text));
    -(len as i32)
}

// The largest block that one device call moves through the Wasm memory: the
// setup contents, a packed batch or a readback. A call holds two copies of it
// at most, f32 values and their bytes, and the allocator keeps a third free.
// The largest scene that passes, 87,381 grains with the Chung integrator,
// runs within 75 MiB of Wasm memory (rust/tests/dem_units.mjs). A larger scene
// is refused from its counts, before anything is packed.
const MAX_TRANSFER: usize = 16 << 20;

fn transfer_fits(sim: &Dem) -> Result<(), DeviceError> {
    if largest_transfer(sim) > MAX_TRANSFER {
        return Err(DeviceError::Size(
            "scene: one transfer exceeds 16 MiB of Wasm memory",
        ));
    }
    // The scratch bytes of the previous call are no longer needed.
    INPUT.with(|input| input.replace(Vec::new()));
    Ok(())
}

// Check the solver for a GPU. Publish the values of the layout and leave the
// mesh triangles and the shear history as f32 bytes in checkpoint_buffer.
#[no_mangle]
pub extern "C" fn dem_device_setup() -> i32 {
    SYSTEM.with_borrow(|s| {
        let Some(sim) = s else { return 0 };
        if let Err(error) = transfer_fits(sim) {
            return refuse(error);
        }
        let setup = match Setup::new(sim) {
            Ok(setup) => setup,
            Err(error) => return refuse(error),
        };
        BATCH.with(|batch| batch.replace(None));
        INPUT.with(|input| input.replace(f32_to_bytes([&setup.triangles, &setup.history])));
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend(setup.layout.values().map(|v| v as f64));
            out.len() as i32
        })
    })
}

// Leave the parameters, grains, spheres and samples of a batch as f32 bytes in
// checkpoint_buffer. Return their total size.
#[no_mangle]
pub extern "C" fn dem_device_begin(dt: f64, steps: usize) -> i32 {
    SYSTEM.with_borrow(|s| {
        let Some(sim) = s else { return 0 };
        if let Err(error) = transfer_fits(sim) {
            return refuse(error);
        }
        let batch = match Batch::new(sim, dt, steps) {
            Ok(batch) => batch,
            Err(error) => return refuse(error),
        };
        let parts = [
            &batch.parameters,
            &batch.state,
            &batch.spheres,
            &batch.samples,
        ];
        let bytes = f32_to_bytes(parts);
        let len = bytes.len();
        INPUT.with(|input| input.replace(bytes));
        BATCH.with(|slot| slot.replace(Some(batch)));
        len as i32
    })
}

// Apply the readback in input_buffer and publish the particles.
#[no_mangle]
pub extern "C" fn dem_device_finish() -> i32 {
    let Some(batch) = BATCH.with(|slot| slot.take()) else {
        return 0;
    };
    // Free the bytes before the solver update allocates.
    let readback = INPUT.with(|bytes| f32_from_bytes(&bytes.take()));
    SYSTEM.with_borrow_mut(|s| {
        let Some(sim) = s else { return 0 };
        match batch.finish(sim, &readback) {
            Ok(()) => export_particles(sim) as i32,
            Err(error) => refuse(error),
        }
    })
}

#[no_mangle]
pub extern "C" fn dem_time() -> f64 {
    SYSTEM.with_borrow(|slot| slot.as_ref().map_or(f64::NAN, Dem::time))
}

pub(super) fn export_particles(sim: &Dem) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        for particle in sim.particles() {
            let p = particle.position;
            let v = particle.velocity;
            out.extend([p.x, p.y, p.z, v.x, v.y, v.z]);
        }
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn dem_reactions() -> usize {
    SYSTEM.with_borrow(|s| {
        let Some(sim) = s else { return 0 };
        DATA.with_borrow_mut(|out| {
            out.clear();
            for f in sim.wall_forces() {
                out.extend([f.x, f.y, f.z]);
            }
            out.len()
        })
    })
}
