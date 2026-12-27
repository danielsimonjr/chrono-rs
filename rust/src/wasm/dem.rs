use super::geometry::{DATA, INPUT};
use crate::{
    dem::{
        boundary::{BoundaryKind, Plate, PositionFunction, MAX_POSITION_SAMPLES},
        device::{largest_transfer, Batch, DeviceError, Setup},
        orient_by_normals,
        record::{collision_time, rolling_acts, ContactPartner, BOUNDARY_PI, PAIR_PI},
        Cone, Cylinder, Dem, Friction, Integrator, Material, Mesh, Plane, Sphere, MAX_MESH_FACES,
        MAX_MESH_VERTICES,
    },
    math::{f32_from_bytes, f32_to_bytes, Frame, Quat, Vec3},
    surface::{ConnectedAsset, TriangleMesh},
};
use std::{cell::RefCell, sync::Arc};
thread_local! {
    pub(super) static SYSTEM:RefCell<Option<Dem>>=const{RefCell::new(None)};
    // The batch that the GPU works on.
    static BATCH: RefCell<Option<Batch>> = const { RefCell::new(None) };
    // Why the last dem_run failed, as dem_step_error reports it.
    static STEP_ERROR: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
}

/// Why the last `dem_run` call failed: 0 it succeeded or none ran, 1 an
/// invalid step or step count, 2 a value that is not finite, 3 more than
/// `MAX_FIXED_PER_CELL` fixed grains in one cell, 4 a grain with more than
/// `MAX_PARTNERS` partners (`MAX_SPHERES_TOUCHED_BY_SPHERE`), 5 no system,
/// 6 a grain at or above the largest safe velocity.
#[no_mangle]
pub extern "C" fn dem_step_error() -> u32 {
    STEP_ERROR.get()
}

fn step_error(error: crate::dem::Error) -> u32 {
    match error {
        crate::dem::Error::InvalidStep => 1,
        crate::dem::Error::NonFinite => 2,
        crate::dem::Error::Crowded => 3,
        crate::dem::Error::TooManyPartners => 4,
        crate::dem::Error::UnsafeVelocity => 6,
    }
}

/// The limits of `ChDemDefines.h`: 0 `MAX_SPHERES_TOUCHED_BY_SPHERE`
/// ([crate::dem::MAX_PARTNERS]), 1 [crate::dem::MAX_FIXED_PER_CELL],
/// 2 `MAX_COUNT_OF_SPHERES_PER_SD`, 3 `MAX_SDs_TOUCHED_BY_SPHERE`; 0 for
/// another code.
#[no_mangle]
pub extern "C" fn dem_limit(what: u32) -> usize {
    match what {
        0 => crate::dem::MAX_PARTNERS,
        1 => crate::dem::MAX_FIXED_PER_CELL,
        2 => crate::dem::units::MAX_SPHERES_PER_SUBDOMAIN as usize,
        3 => crate::dem::units::MAX_SUBDOMAINS_PER_SPHERE,
        _ => 0,
    }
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

fn surface(kind: u32) -> Option<crate::dem::Surface> {
    use crate::dem::Surface;
    [Surface::Pair, Surface::Wall, Surface::Mesh]
        .get(kind as usize)
        .copied()
}

/// SetKn, SetGn, SetStaticFrictionCoeff, SetKt, SetGt and SetSpinningCoeff of
/// one surface (0 SPH2SPH, 1 SPH2WALL, 2 SPH2MESH).
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn dem_set_surface(
    kind: u32,
    normal_stiffness: f64,
    normal_damping: f64,
    friction: f64,
    tangential_stiffness: f64,
    tangential_damping: f64,
    spinning: f64,
) -> bool {
    let Some(surface) = surface(kind) else {
        return false;
    };
    let c = crate::dem::SurfaceCoefficients {
        normal_stiffness,
        normal_damping,
        friction,
        tangential_stiffness,
        tangential_damping,
        spinning,
    };
    SYSTEM.with_borrow_mut(|s| {
        s.as_mut()
            .is_some_and(|sim| sim.set_surface_coefficients(surface, c))
    })
}

/// The six coefficients of one surface; returns 6, or 0 for a bad surface.
#[no_mangle]
pub extern "C" fn dem_surface(kind: u32) -> usize {
    let values = surface(kind).and_then(|surface| {
        SYSTEM.with_borrow(|s| {
            s.as_ref().map(|sim| {
                let c = sim.surface_coefficients(surface);
                [
                    c.normal_stiffness,
                    c.normal_damping,
                    c.friction,
                    c.tangential_stiffness,
                    c.tangential_damping,
                    c.spinning,
                ]
            })
        })
    });
    let Some(values) = values else { return 0 };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(values);
        out.len()
    })
}

/// SetYoungModulus_MESH, SetPoissonRatio_MESH and SetRestitution_MESH (set 1),
/// or the wall material again (set 0).
#[no_mangle]
pub extern "C" fn dem_set_mesh_material(
    young: f64,
    poisson: f64,
    restitution: f64,
    set: u32,
) -> bool {
    let material = match set {
        0 => None,
        1 => Some(Material {
            young,
            poisson,
            restitution,
        }),
        _ => return false,
    };
    SYSTEM.with_borrow_mut(|s| {
        s.as_mut()
            .is_some_and(|sim| sim.set_mesh_material(material))
    })
}

/// SetVerbosity (what 0), SetMeshVerbosity (1), SetParticleOutputMode (2)
/// and SetParticleOutputFlags (3) with their enum values; -1 reads. Returns
/// the setting, or -1 for another value or without a system, unchanged.
#[no_mangle]
pub extern "C" fn dem_output(what: u32, value: i32) -> i32 {
    use crate::dem::output::{MeshVerbosity, OutputMode, Verbosity};
    SYSTEM.with_borrow_mut(|s| {
        let Some(sim) = s.as_mut() else { return -1 };
        let index = usize::try_from(value).ok();
        let verbosity = [Verbosity::Quiet, Verbosity::Info, Verbosity::Metrics];
        let mesh = [MeshVerbosity::Quiet, MeshVerbosity::Info];
        let modes = [
            OutputMode::Csv,
            OutputMode::Binary,
            OutputMode::Hdf5,
            OutputMode::None,
        ];
        let ok = match (what, index) {
            (0..=3, None) if value == -1 => true,
            (0, Some(i)) => verbosity.get(i).map(|&v| sim.set_verbosity(v)).is_some(),
            (1, Some(i)) => mesh.get(i).map(|&v| sim.set_mesh_verbosity(v)).is_some(),
            (2, Some(i)) => modes.get(i).map(|&v| sim.set_output_mode(v)).is_some(),
            (3, Some(_)) => sim.set_output_flags(value as u32),
            _ => false,
        };
        if !ok {
            return -1;
        }
        match what {
            0 => sim.verbosity() as i32,
            1 => sim.mesh_verbosity() as i32,
            2 => sim.output_mode() as i32,
            _ => sim.output_flags() as i32,
        }
    })
}

/// SetFixedStepSize (s) for a positive size; another value only reads.
/// Returns GetFixedStepSize, or NaN without a system.
#[no_mangle]
pub extern "C" fn dem_fixed_step(size: f64) -> f64 {
    SYSTEM.with_borrow_mut(|s| {
        s.as_mut().map_or(f64::NAN, |sim| {
            if size > 0. {
                sim.set_fixed_step_size(size);
            }
            sim.fixed_step_size()
        })
    })
}

/// The step count AdvanceSimulation takes for a duration (s), or -1.
#[no_mangle]
pub extern "C" fn dem_advance_steps(duration: f64) -> i32 {
    SYSTEM.with_borrow(|s| {
        s.as_ref()
            .and_then(|sim| sim.advance_steps(duration))
            .map_or(-1, |n| n as i32)
    })
}

/// ReadCsvParticles and ReadParticleFile: grains from the CSV text in the
/// input buffer, at most `rows` of them (-1 for all). Returns the number
/// of grains added, or -1 with the system unchanged. One call reads at most
/// [MAX_RECORDS] grains from at most 16 MiB of text, so that it stays
/// within the memory of one Wasm call.
#[no_mangle]
pub extern "C" fn dem_read_particle_csv(rows: i32) -> i32 {
    let Some(text) = INPUT.with_borrow(|b| {
        (b.len() <= MAX_TRANSFER)
            .then(|| std::str::from_utf8(b).ok().map(str::to_owned))
            .flatten()
    }) else {
        return -1;
    };
    let rows = usize::try_from(rows).unwrap_or(usize::MAX);
    let lines = text
        .lines()
        .filter(|l| !l.trim_start_matches(' ').is_empty());
    if lines.count().saturating_sub(1).min(rows) > MAX_RECORDS {
        return -1;
    }
    with_dem(None, |sim| sim.read_particle_csv(&text, rows))
        .and_then(|n| i32::try_from(n).ok())
        .unwrap_or(-1)
}

/// WriteParticleFile: the file bytes into the input buffer. Returns the
/// length, or -1 for HDF5 output or without a system.
#[no_mangle]
pub extern "C" fn dem_particle_file() -> isize {
    let Some(bytes) = SYSTEM.with_borrow(|s| s.as_ref().and_then(|sim| sim.particle_file())) else {
        return -1;
    };
    let len = bytes.len() as isize;
    INPUT.with(|input| input.replace(bytes));
    len
}

/// SetMaxSafeVelocity (m/s, infinity for none) for a positive value; another
/// value only reads. Returns the limit, or NaN without a system.
#[no_mangle]
pub extern "C" fn dem_max_safe_velocity(limit: f64) -> f64 {
    with_dem(f64::NAN, |sim| {
        sim.set_max_safe_velocity(limit);
        sim.max_safe_velocity()
    })
}

/// GetRTF after an advance of `advanced` seconds of simulation that took
/// `elapsed` seconds; NaN values only read. Returns NaN without a system.
#[no_mangle]
pub extern "C" fn dem_rtf(elapsed: f64, advanced: f64) -> f64 {
    with_dem(f64::NAN, |sim| {
        sim.record_advance_time(elapsed, advanced);
        f64::from(sim.rtf())
    })
}

/// UseMeshNormals: vertices, faces, normals and one normal index per face
/// corner in the mesh buffer. Writes the faces with corrected winding and
/// returns three per face, or 0 for invalid input.
#[no_mangle]
pub extern "C" fn dem_orient_faces(nv: usize, nt: usize, nn: usize) -> usize {
    DATA.with_borrow_mut(|data| {
        let faces = orient_faces(data, nv, nt, nn);
        data.clear();
        data.extend(faces.iter().flatten().map(|&i| i as f64));
        data.len()
    })
}

fn orient_faces(data: &[f64], nv: usize, nt: usize, nn: usize) -> Option<Vec<usize>> {
    if nv > MAX_MESH_VERTICES || nt > MAX_MESH_FACES || nn > MAX_MESH_VERTICES {
        return None;
    }
    if data.len() != 3 * (nv + 2 * nt + nn) {
        return None;
    }
    let (rows, _) = data.as_chunks::<3>();
    let points = |rows: &[[f64; 3]]| rows.iter().map(|r| Vec3::new(r[0], r[1], r[2])).collect();
    let ids = |rows: &[[f64; 3]], n: usize| -> Option<Vec<[usize; 3]>> {
        let valid = |v: &f64| v.fract() == 0. && *v >= 0. && *v < n as f64;
        (rows.iter())
            .map(|r| r.iter().all(valid).then(|| r.map(|v| v as usize)))
            .collect()
    };
    let (vertices, rows) = rows.split_at(nv);
    let (faces, rows) = rows.split_at(nt);
    let (normals, indices) = rows.split_at(nn);
    let mesh = TriangleMesh::new(points(vertices), ids(faces, nv)?).ok()?;
    let mut asset = ConnectedAsset::new(mesh);
    asset.normals = points(normals);
    asset.normal_indices = (ids(indices, nn)?.iter())
        .map(|row| row.map(Some))
        .collect();
    Some(orient_by_normals(&asset)?.faces().concat())
}

/// A text file of the system into the input buffer: 0 WriteMesh of mesh
/// `id`, 1 WriteMeshes, 2 WriteContactInfoFile, 3 WriteContactHistoryFile.
/// Returns the length, or -1 where the function gives no file.
#[no_mangle]
pub extern "C" fn dem_text_file(what: u32, id: usize) -> isize {
    let text = with_dem(None, |sim| match what {
        0 => sim.mesh_file(id),
        1 => sim.meshes_file(),
        2 => sim.contact_info_file(),
        3 => sim.contact_history_file(),
        _ => None,
    });
    let Some(text) = text else { return -1 };
    let len = text.len() as isize;
    INPUT.with(|input| input.replace(text.into_bytes()));
    len
}

/// ReadContactHistoryFile: the text in the input buffer (at most 16 MiB).
/// Returns the number of contacts, or -1 with the system unchanged.
#[no_mangle]
pub extern "C" fn dem_read_contact_history() -> i32 {
    INPUT
        .with_borrow(|b| {
            let text = std::str::from_utf8(b).ok()?;
            (b.len() <= MAX_TRANSFER).then_some(())?;
            with_dem(None, |sim| sim.read_contact_history(text))
        })
        .and_then(|n| i32::try_from(n).ok())
        .unwrap_or(-1)
}

/// ShowJSONUsage: the text into the input buffer. Returns its length.
#[no_mangle]
pub extern "C" fn dem_json_usage() -> usize {
    let text = crate::dem::json::JSON_USAGE.as_bytes();
    INPUT.with(|input| input.replace(text.to_vec()));
    text.len()
}

/// EnableMeshCollision (flag 0 or 1); -1 reads. Returns the flag, or -1 for
/// another value or without a system.
#[no_mangle]
pub extern "C" fn dem_mesh_collision(flag: i32) -> i32 {
    SYSTEM.with_borrow_mut(|s| {
        let Some(sim) = s.as_mut() else { return -1 };
        match flag {
            0 | 1 => sim.set_mesh_collision(flag == 1),
            -1 => {}
            _ => return -1,
        }
        i32::from(sim.mesh_collision())
    })
}

/// SetAdhesionRatio_SPH2MESH (set 1), or the wall ratio again (set 0).
#[no_mangle]
pub extern "C" fn dem_set_mesh_adhesion(ratio: f64, set: u32) -> bool {
    let ratio = match set {
        0 => None,
        1 => Some(ratio),
        _ => return false,
    };
    SYSTEM.with_borrow_mut(|s| s.as_mut().is_some_and(|sim| sim.set_mesh_adhesion(ratio)))
}

/// SetSimTime: returns false for a negative or non-finite time.
#[no_mangle]
pub extern "C" fn dem_set_time(time: f64) -> bool {
    SYSTEM.with_borrow_mut(|s| s.as_mut().is_some_and(|sim| sim.set_time(time)))
}

/// SetGravitationalAcceleration (m/s²).
#[no_mangle]
pub extern "C" fn dem_set_gravity(x: f64, y: f64, z: f64) -> bool {
    SYSTEM.with_borrow_mut(|s| {
        s.as_mut()
            .is_some_and(|sim| sim.set_gravity(Vec3::new(x, y, z)))
    })
}

/// Gravity, the grain radius and mass: writes 5 values and returns 5, or 0
/// without a system.
#[no_mangle]
pub extern "C" fn dem_settings() -> usize {
    let values = SYSTEM.with_borrow(|s| {
        s.as_ref().map(|sim| {
            let g = sim.gravity();
            [g.x, g.y, g.z, sim.radius(), sim.mass()]
        })
    });
    let Some(values) = values else { return 0 };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(values);
        out.len()
    })
}

/// SetParticlePosition (what 0) and SetParticleVelocity (what 1) of one grain.
#[no_mangle]
pub extern "C" fn dem_set_particle(what: u32, id: usize, x: f64, y: f64, z: f64) -> bool {
    let v = Vec3::new(x, y, z);
    SYSTEM.with_borrow_mut(|s| {
        s.as_mut().is_some_and(|sim| match what {
            0 => sim.set_particle_position(id, v),
            1 => sim.set_particle_velocity(id, v),
            _ => false,
        })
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

fn vector_out(v: Option<Vec3>) -> usize {
    let Some(v) = v else { return 0 };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([v.x, v.y, v.z]);
        out.len()
    })
}

fn with_dem<T>(fallback: T, f: impl FnOnce(&mut Dem) -> T) -> T {
    SYSTEM.with_borrow_mut(|slot| slot.as_mut().map_or(fallback, f))
}

/// Kind code of a boundary ID (0 wall, 1 plane, 2 cylinder, 3 cone,
/// 4 sphere) times 65536 plus its index, or -1 for an unused ID.
#[no_mangle]
pub extern "C" fn dem_boundary_kind(id: usize) -> i64 {
    with_dem(-1, |sim| {
        let (code, index) = match sim.boundary_kind(id) {
            Some(BoundaryKind::Wall(k)) => (0, k),
            Some(BoundaryKind::Plane(k)) => (1, k),
            Some(BoundaryKind::Cylinder(k)) => (2, k),
            Some(BoundaryKind::Cone(k)) => (3, k),
            Some(BoundaryKind::Sphere(k)) => (4, k),
            None => return -1,
        };
        code * 65536 + index as i64
    })
}

/// CreateCustomizedPlate: refused, -1, as the C++ cannot run a plate.
#[no_mangle]
pub extern "C" fn dem_add_plate(
    cx: f64,
    cy: f64,
    cz: f64,
    nx: f64,
    ny: f64,
    nz: f64,
    h: f64,
) -> i64 {
    let plate = Plate {
        center: Vec3::new(cx, cy, cz),
        normal: Vec3::new(nx, ny, nz),
        half_width: h,
    };
    with_dem(-1, |sim| sim.add_plate(plate).map_or(-1, |id| id as i64))
}

/// Number of boundary IDs, the six walls included.
#[no_mangle]
pub extern "C" fn dem_boundary_id_count() -> usize {
    with_dem(0, |sim| sim.boundary_id_count())
}

/// The ID of a boundary from the codes of dem_boundary_kind, or -1.
#[no_mangle]
pub extern "C" fn dem_boundary_id(code: u32, index: usize) -> i64 {
    let kind = match code {
        0 => BoundaryKind::Wall(index),
        1 => BoundaryKind::Plane(index),
        2 => BoundaryKind::Cylinder(index),
        3 => BoundaryKind::Cone(index),
        4 => BoundaryKind::Sphere(index),
        _ => return -1,
    };
    with_dem(-1, |sim| sim.boundary_id(kind).map_or(-1, |id| id as i64))
}

#[no_mangle]
pub extern "C" fn dem_set_boundary_active(id: usize, active: u32) -> bool {
    with_dem(false, |sim| match active {
        0 => sim.disable_boundary(id),
        1 => sim.enable_boundary(id),
        _ => false,
    })
}

/// 1 active, 0 inactive, -1 for an unused ID.
#[no_mangle]
pub extern "C" fn dem_boundary_active(id: usize) -> i32 {
    with_dem(-1, |sim| sim.is_boundary_active(id).map_or(-1, i32::from))
}

#[no_mangle]
pub extern "C" fn dem_set_boundary_tracking(id: usize, track: u32) -> bool {
    track <= 1 && with_dem(false, |sim| sim.set_boundary_force_tracking(id, track == 1))
}

/// 1 tracked, 0 untracked, -1 for a wall or unused ID.
#[no_mangle]
pub extern "C" fn dem_boundary_tracking(id: usize) -> i32 {
    with_dem(-1, |sim| {
        sim.boundary_force_tracking(id).map_or(-1, i32::from)
    })
}

/// Read `count` samples of (time, x, y, z) from mesh_values: up to
/// MAX_POSITION_SAMPLES of them; zero samples select the zero function.
fn read_samples(count: usize) -> Option<PositionFunction> {
    if count > MAX_POSITION_SAMPLES {
        return None;
    }
    DATA.with_borrow(|data| {
        if data.len() != 4 * count {
            return None;
        }
        if count == 0 {
            return Some(PositionFunction::Zero);
        }
        let samples: Vec<_> = data
            .as_chunks::<4>()
            .0
            .iter()
            .map(|&[t, x, y, z]| (t, Vec3::new(x, y, z)))
            .collect();
        PositionFunction::table(&samples)
    })
}

/// SetBCOffsetFunction from `count` samples in mesh_values.
#[no_mangle]
pub extern "C" fn dem_set_boundary_offset(id: usize, count: usize) -> bool {
    let Some(function) = read_samples(count) else {
        return false;
    };
    with_dem(false, |sim| sim.set_boundary_offset(id, function))
}

#[no_mangle]
pub extern "C" fn dem_boundary_offset(id: usize) -> usize {
    vector_out(with_dem(None, |sim| sim.boundary_offset(id)))
}

/// GetBCReactionForces: 3, or 0 where C++ returns false.
#[no_mangle]
pub extern "C" fn dem_boundary_reaction(id: usize) -> usize {
    vector_out(with_dem(None, |sim| sim.boundary_reaction(id)))
}

#[no_mangle]
pub extern "C" fn dem_boundary_position(id: usize) -> usize {
    vector_out(with_dem(None, |sim| sim.boundary_position(id)))
}

#[no_mangle]
pub extern "C" fn dem_set_plane_rotation(
    id: usize,
    cx: f64,
    cy: f64,
    cz: f64,
    wx: f64,
    wy: f64,
    wz: f64,
) -> bool {
    with_dem(false, |sim| {
        sim.set_plane_rotation(id, Vec3::new(cx, cy, cz), Vec3::new(wx, wy, wz))
    })
}

#[no_mangle]
pub extern "C" fn dem_set_sphere_position(id: usize, x: f64, y: f64, z: f64) -> bool {
    with_dem(false, |sim| sim.set_sphere_position(id, Vec3::new(x, y, z)))
}

#[no_mangle]
pub extern "C" fn dem_set_sphere_velocity(id: usize, x: f64, y: f64, z: f64) -> bool {
    with_dem(false, |sim| sim.set_sphere_velocity(id, Vec3::new(x, y, z)))
}

#[no_mangle]
pub extern "C" fn dem_sphere_velocity(id: usize) -> usize {
    vector_out(with_dem(None, |sim| sim.sphere_velocity(id)))
}

/// SetBDFixed; -1 reads the flag without a change.
#[no_mangle]
pub extern "C" fn dem_box_fixed(fixed: i32) -> i32 {
    with_dem(-1, |sim| {
        match fixed {
            0 | 1 => sim.set_box_fixed(fixed == 1),
            -1 => {}
            _ => return -1,
        }
        i32::from(sim.box_fixed())
    })
}

/// setBDWallsMotionFunction from `count` samples in mesh_values.
#[no_mangle]
pub extern "C" fn dem_set_box_motion(count: usize) -> bool {
    let Some(function) = read_samples(count) else {
        return false;
    };
    with_dem(false, |sim| {
        sim.set_box_motion(function);
        true
    })
}

#[no_mangle]
pub extern "C" fn dem_set_box_center(x: f64, y: f64, z: f64) -> bool {
    with_dem(false, |sim| sim.set_box_center(Vec3::new(x, y, z)))
}

#[no_mangle]
pub extern "C" fn dem_box_center() -> usize {
    vector_out(with_dem(None, |sim| Some(sim.box_center())))
}

/// Set (0 or 1) or read (-1) the choice of the C++ results.
#[no_mangle]
pub extern "C" fn dem_compiled_quirks(on: i32) -> i32 {
    with_dem(-1, |sim| {
        match on {
            0 | 1 => sim.set_compiled_quirks(on == 1),
            -1 => {}
            _ => return -1,
        }
        i32::from(sim.compiled_quirks())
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

/// Maximum grain speed in m/s, or NaN without a finite maximum.
#[no_mangle]
pub extern "C" fn dem_max_particle_speed() -> f64 {
    SYSTEM.with_borrow(|slot| {
        slot.as_ref()
            .and_then(Dem::max_particle_speed)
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

/// SetRecordingContactInfo (0 or 1); -1 reads the flag.
#[no_mangle]
pub extern "C" fn dem_recording(on: i32) -> i32 {
    with_dem(-1, |sim| {
        match on {
            0 | 1 => sim.set_recording_contact_info(on == 1),
            -1 => {}
            _ => return -1,
        }
        i32::from(sim.recording_contact_info())
    })
}

/// CHDEM_FRICTION_MODE of the contact law: 0, 1 or 2, or -1.
#[no_mangle]
pub extern "C" fn dem_friction_mode() -> i32 {
    with_dem(-1, |sim| sim.friction_mode() as i32)
}

/// Values of one contact record: particle, partner, boundary flag, normal
/// and tangential force, tangential displacement, rolling torque, v_rot and
/// collision time.
pub(super) const RECORD_VALUES: usize = 19;

/// Contact records that one call of dem_contacts returns: 10 MiB of values.
pub const MAX_RECORDS: usize = 1 << 16;

/// GetContacts: the number of records, each of RECORD_VALUES values, -1
/// where C++ returns false, or -2 for more than MAX_RECORDS records.
#[no_mangle]
pub extern "C" fn dem_contacts() -> i64 {
    SYSTEM.with_borrow(|slot| {
        let Some(list) = slot.as_ref().and_then(Dem::contacts) else {
            return -1;
        };
        if list.len() > MAX_RECORDS {
            return -2;
        }
        DATA.with_borrow_mut(|out| {
            out.clear();
            if out.try_reserve_exact(RECORD_VALUES * list.len()).is_err() {
                return -1;
            }
            for r in list {
                out.extend([
                    r.particle as f64,
                    r.partner as f64,
                    f64::from(u8::from(r.boundary)),
                ]);
                for v in [
                    r.normal_force,
                    r.tangential_force,
                    r.tangential_displacement,
                    r.rolling_torque,
                    r.rolling_velocity,
                ] {
                    out.extend([v.x, v.y, v.z]);
                }
                out.push(r.collision_time);
            }
            list.len() as i64
        })
    })
}

/// The per-contact getters: 0 normal force, 1 sliding friction force,
/// 2 rolling friction torque, 3 v_rot, 4 collision time. Returns the count
/// of values (3 or 1), or 0 without recording or for a bad `what`.
#[no_mangle]
pub extern "C" fn dem_contact_value(
    what: u32,
    particle: usize,
    partner: usize,
    boundary: u32,
) -> usize {
    let partner = match boundary {
        0 => ContactPartner::Particle(partner),
        1 => ContactPartner::Boundary(partner),
        _ => return 0,
    };
    let value = SYSTEM.with_borrow(|slot| {
        let sim = slot.as_ref()?;
        Some(match what {
            0 => sim.normal_force(particle, partner)?,
            1 => sim.sliding_friction_force(particle, partner)?,
            2 => sim.rolling_friction_torque(particle, partner)?,
            3 => sim.rolling_velocity(particle, partner)?,
            4 => Vec3::new(
                sim.rolling_collision_time(particle, partner)?,
                f64::NAN,
                f64::NAN,
            ),
            _ => return None,
        })
    });
    let Some(v) = value else { return 0 };
    DATA.with_borrow_mut(|out| {
        out.clear();
        if what == 4 {
            out.push(v.x);
        } else {
            out.extend([v.x, v.y, v.z]);
        }
        out.len()
    })
}

/// getNeighbors: pairs of (kind 0 grain or 1 boundary, index); returns the
/// number of partners or -1 for an unknown grain.
#[no_mangle]
pub extern "C" fn dem_neighbors(particle: usize) -> i64 {
    let Some(list) = SYSTEM.with_borrow(|slot| slot.as_ref()?.neighbors(particle)) else {
        return -1;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        for p in &list {
            out.extend(match *p {
                ContactPartner::Particle(j) => [0., j as f64],
                ContactPartner::Boundary(id) => [1., id as f64],
            });
        }
        list.len() as i64
    })
}

/// GetParticleLinAcc: 3 values, or 0 for an unknown grain.
#[no_mangle]
pub extern "C" fn dem_particle_acceleration(particle: usize) -> usize {
    vector_out(SYSTEM.with_borrow(|slot| slot.as_ref()?.particle_acceleration(particle)))
}

/// materialPropertyCombine of ChDemUtilities.h: writes E_eff and G_eff (Pa)
/// and returns 2, or 0 for a modulus that is not positive and finite.
#[no_mangle]
pub extern "C" fn dem_material_property_combine(y1: f64, y2: f64, nu1: f64, nu2: f64) -> usize {
    let Some((e, g)) = crate::dem::utilities::material_property_combine(y1, y2, nu1, nu2) else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([e, g]);
        out.len()
    })
}

/// pretty_format_bytes of ChDemUtilities.h: leaves the text in the byte
/// buffer and returns its length.
#[no_mangle]
pub extern "C" fn dem_pretty_format_bytes(bytes: u64) -> usize {
    let text = crate::dem::utilities::pretty_format_bytes(bytes).into_bytes();
    let len = text.len();
    INPUT.with(|input| input.replace(text));
    len
}

/// beta of the material-based law for a restitution in [0, 1], as the pair
/// line of ChDemSMC.cuh (boundary 0) or the boundary line of
/// ChDemBoundaryConditions.cuh (boundary 1) computes it. NaN for another
/// restitution or flag.
#[no_mangle]
pub extern "C" fn dem_restitution_beta(restitution: f64, boundary: u32) -> f64 {
    if boundary > 1 || !(0.0..=1.0).contains(&restitution) {
        return f64::NAN;
    }
    crate::dem::restitution_beta(restitution, boundary == 1)
}

/// evaluateRollingFriction (kind 0) and EvaluateRollingFriction (kind 1):
/// writes whether rolling acts and t_collision (-1 for none). Returns 2, or
/// 0 for a bad kind.
#[no_mangle]
pub extern "C" fn dem_rolling_delay(
    kind: u32,
    young: f64,
    radius: f64,
    beta: f64,
    mass: f64,
    duration: f64,
) -> usize {
    let pi = match kind {
        0 => PAIR_PI,
        1 => BOUNDARY_PI,
        _ => return 0,
    };
    let acts = rolling_acts(young, radius, beta, mass, duration, pi);
    let time = collision_time(young, radius, beta, mass, pi).unwrap_or(-1.);
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([f64::from(u8::from(acts)), time]);
        out.len()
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
        let Some(sim) = s else {
            STEP_ERROR.set(5);
            return 0;
        };
        let fail = |e| {
            STEP_ERROR.set(step_error(e));
            0
        };
        match count {
            1 => {
                if let Err(e) = sim.step(dt) {
                    return fail(e);
                }
            }
            2..=4096 => {
                // Commit only if the complete batch succeeds.
                let mut next = sim.clone();
                for _ in 0..count {
                    if let Err(e) = next.step(dt) {
                        return fail(e);
                    }
                }
                *sim = next;
            }
            _ => return fail(crate::dem::Error::InvalidStep),
        }
        STEP_ERROR.set(0);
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

/// Positions and velocities of the grains (6 values each), as a step
/// returns them; 0 without a system or grains.
#[no_mangle]
pub extern "C" fn dem_particles() -> usize {
    SYSTEM.with_borrow(|s| s.as_ref().map_or(0, export_particles))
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
