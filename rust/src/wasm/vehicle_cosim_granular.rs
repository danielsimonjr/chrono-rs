//! Wasm exports of the granular terrain nodes of the vehicle co-simulation
//! (`ChVehicleCosimTerrainNodeGranularOMP`, [GranularOmpTerrain], and
//! `ChVehicleCosimTerrainNodeGranularDEM`, [GranularDemTerrain]): one bed of
//! each per instance, built from a specification text, settled and stepped,
//! with its bodies or particles, contact count, kinetic energy and contact
//! loads read back through the DATA buffer (`output_buffer`).
use super::geometry::{DATA, INPUT};
use crate::math::Vec3;
use crate::mbs_yaml::utils::ContactMaterial;
use crate::physics::contact_material::{ContactMaterialSmc, ContactMethod};
use crate::vehicle_cosim::{
    CosimGeometry, CosimMesh, DemFriction, GranularDemTerrain, GranularOmpTerrain, InterfaceType,
    MeshState, Terrain, TerrainSetup,
};
use std::cell::RefCell;

thread_local! {
    static BED: RefCell<Option<GranularOmpTerrain>> = const { RefCell::new(None) };
    static DEM_BED: RefCell<Option<GranularDemTerrain>> = const { RefCell::new(None) };
}

fn publish(values: &[f64]) -> usize {
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend_from_slice(values);
        d.len()
    })
}

/// Most particles and most contacts of a step of an OMP bed in Wasm, by
/// contact method: a step takes 90 MiB at these limits, most of it for the
/// contact rows (NSC) or the contact history of the bodies (SMC).
const SMC_LIMITS: [usize; 2] = [10_000, 32_000];
const NSC_LIMITS: [usize; 2] = [3840, 12_000];

pub(super) fn contact_method(nsc: bool) -> ContactMethod {
    if nsc {
        ContactMethod::Nsc
    } else {
        ContactMethod::Smc
    }
}

/// The specification text and, after a NUL, the text of a checkpoint file.
fn spec_and_checkpoint(b: &[u8]) -> Option<(&str, Option<&str>)> {
    let text = std::str::from_utf8(b).ok()?;
    Some(match text.split_once('\0') {
        Some((spec, checkpoint)) => (spec, Some(checkpoint)),
        None => (text, None),
    })
}

/// `text` into INPUT; its length plus one, or 0 for None.
fn put_text(text: Option<String>) -> usize {
    text.map_or(0, |t| {
        let n = t.len();
        INPUT.with(|p| p.replace(t.into_bytes()));
        n + 1
    })
}

/// Build a bed from the GRANULAR_OMP specification text in INPUT (at most
/// 64 KiB; a NUL and the text of a checkpoint of at most 16 MiB may follow,
/// `SetInputFromCheckpoint`), with terrain step `step_size` (s) and settling time
/// `settling_time` (s); `compiled_quirks` reproduces the compiled reader and
/// `nsc` takes NSC contact in place of SMC.
/// The bed is constructed at once (at most 10,000 particles, or 3840 with NSC
/// contact); a step of more than 32,000 contacts (12,000) fails. False, with
/// the previous bed kept, for an invalid text or value.
#[no_mangle]
pub extern "C" fn granular_omp_open(
    step_size: f64,
    settling_time: f64,
    compiled_quirks: bool,
    nsc: bool,
) -> bool {
    let Some(mut bed) = INPUT.with_borrow(|b| {
        let (spec, checkpoint) = spec_and_checkpoint(b)?;
        let mut bed =
            GranularOmpTerrain::from_json_with(spec, contact_method(nsc), compiled_quirks).ok()?;
        let [particles, contacts] = if nsc { NSC_LIMITS } else { SMC_LIMITS };
        bed.set_limits(particles, contacts);
        checkpoint
            .is_none_or(|c| bed.set_checkpoint(c))
            .then_some(bed)
    }) else {
        return false;
    };
    bed.step_size = step_size;
    bed.settling_time = settling_time;
    if bed.construct().is_err() {
        return false;
    }
    BED.with(|s| s.replace(Some(bed)));
    true
}

/// `Settle`: the number of steps taken, or -1 with the bed unchanged (no
/// bed, more than 2^20 steps, a failed step).
#[no_mangle]
pub extern "C" fn granular_omp_settle() -> i32 {
    BED.with_borrow_mut(|b| match b.as_mut().map(GranularOmpTerrain::settle) {
        Some(Ok(s)) => i32::try_from(s.steps).unwrap_or(-1),
        _ => -1,
    })
}

/// `EnableSettlingOutput`: the next [granular_omp_settle] keeps particle
/// files at `fps` per second, or none for 0. False, unchanged, without a bed
/// or for another value.
#[no_mangle]
pub extern "C" fn granular_omp_settling_output(fps: f64) -> bool {
    BED.with_borrow_mut(|b| match b {
        Some(b) if fps == 0. || (fps.is_finite() && fps > 0.) => {
            b.settling_output = fps > 0.;
            if fps > 0. {
                b.settling_fps = fps;
            }
            true
        }
        _ => false,
    })
}

/// A file of the bed into INPUT: `kind` 0 the particle file of
/// `OnOutputData`, 1 the checkpoint, 2 the settling file `k` (from 0), 3
/// `settling_stats.info` with the wall-clock time `time` (s). Returns the
/// length plus one, or 0 for no such file.
#[no_mangle]
pub extern "C" fn granular_omp_text(kind: u32, k: usize, time: f64) -> usize {
    put_text(BED.with_borrow(|b| {
        let b = b.as_ref()?;
        match kind {
            0 => b.particle_file(),
            1 => b.write_checkpoint(),
            2 => b.settling_files().get(k).cloned(),
            3 => b.settling_info(time),
            _ => None,
        }
    }))
}

/// The little-endian doubles of INPUT, None when its length is not a multiple
/// of eight bytes.
fn input_doubles() -> Option<Vec<f64>> {
    INPUT.with_borrow(|b| {
        let (values, rest) = b.as_chunks::<8>();
        rest.is_empty()
            .then(|| values.iter().map(|v| f64::from_le_bytes(*v)).collect())
    })
}

/// An index or count held in a double.
fn whole(x: f64) -> Option<usize> {
    (x.fract() == 0. && (0. ..=f64::from(i32::MAX)).contains(&x)).then_some(x as usize)
}

/// The objects of [granular_omp_open_mesh].
fn mesh_setup(v: &[f64]) -> Option<TerrainSetup> {
    let mut setup = TerrainSetup {
        interface: Some(InterfaceType::Mesh),
        ..TerrainSetup::default()
    };
    let mut rest = v;
    while let [mass, mu, cr, young, poisson, kn, gn, kt, gt, vertices, faces, tail @ ..] = rest {
        let (vertices, faces) = (whole(*vertices)?, whole(*faces)?);
        let (corners, tail) = tail.split_at_checked(faces.checked_mul(3)?)?;
        // The proxies read only the number of vertices.
        if vertices > corners.len() {
            return None;
        }
        let corner = |x: f64| i32::try_from(whole(x)?).ok();
        let mesh = CosimMesh {
            vertices: vec![Vec3::ZERO; vertices],
            face_vertices: corners
                .as_chunks::<3>()
                .0
                .iter()
                .map(|&[a, b, c]| Some([corner(a)?, corner(b)?, corner(c)?]))
                .collect::<Option<_>>()?,
            ..CosimMesh::default()
        };
        let f = |x: f64| x as f32;
        setup.geometry.push(CosimGeometry {
            materials: vec![ContactMaterial {
                mu: f(*mu),
                cr: f(*cr),
                young: f(*young),
                poisson: f(*poisson),
                kn: f(*kn),
                gn: f(*gn),
                kt: f(*kt),
                gt: f(*gt),
            }],
            meshes: vec![mesh],
            ..CosimGeometry::default()
        });
        setup.object_map.push(setup.load_mass.len());
        setup.load_mass.push(*mass);
        setup.locations.push(Vec3::ZERO);
        rest = tail;
    }
    (rest.is_empty() && !setup.geometry.is_empty()).then_some(setup)
}

/// `OnInitialize` with the MESH interface: one proxy body per face of the
/// objects in INPUT, doubles for each object: load mass (kg), the SMC material
/// (friction, restitution, Young modulus in Pa, Poisson ratio, kn, gn, kt, gt),
/// the number of vertices (at most three per face) and of faces, then three
/// vertex indices per face. The time of the bed restarts at zero. False, with
/// the bed unchanged, for invalid objects, a bed that has proxies already or
/// more bodies than the system takes.
#[no_mangle]
pub extern "C" fn granular_omp_open_mesh() -> bool {
    let Some(setup) = input_doubles().and_then(|v| mesh_setup(&v)) else {
        return false;
    };
    BED.with_borrow_mut(|b| {
        b.as_mut().is_some_and(|b| {
            let proxies = b
                .system()
                .is_none_or(|s| s.bodies().len() > b.num_particles() + 1);
            !proxies && b.on_initialize(&setup).is_ok()
        })
    })
}

/// `UpdateMeshProxy` of object `i`: the vertex positions (m), then the
/// velocities (m/s) in INPUT, three doubles each. False, with the bed
/// unchanged, for no such object, another number of vertices or a value that
/// is not finite.
#[no_mangle]
pub extern "C" fn granular_omp_move_mesh(i: usize) -> bool {
    let Some(v) = input_doubles() else {
        return false;
    };
    let (p, dp) = v.split_at(v.len() / 2);
    let vectors = |v: &[f64]| -> Vec<Vec3> {
        let v = v.as_chunks::<3>().0.iter();
        v.map(|&[x, y, z]| Vec3::new(x, y, z)).collect()
    };
    let state = MeshState {
        vpos: vectors(p),
        vvel: vectors(dp),
    };
    BED.with_borrow_mut(|b| {
        b.as_mut().is_some_and(|b| {
            let ok = v.len().is_multiple_of(6)
                && b.mesh_vertices(i) == Some(state.vpos.len())
                && v.iter().all(|x| x.is_finite());
            if ok {
                b.update_mesh_proxy(i, &state);
            }
            ok
        })
    })
}

/// `GetForceMeshProxy` of object `i` into DATA: for each vertex in contact
/// its index and the force on it (N). Returns the count of values plus one, or
/// 0 for no such object.
#[no_mangle]
pub extern "C" fn granular_omp_mesh_force(i: usize) -> usize {
    BED.with_borrow_mut(|b| {
        let Some(b) = b.as_mut().filter(|b| b.mesh_vertices(i).is_some()) else {
            return 0;
        };
        let contact = b.mesh_force(i);
        let values: Vec<f64> = contact
            .vidx
            .iter()
            .zip(&contact.vforce)
            .flat_map(|(&k, f)| [f64::from(k), f.x, f.y, f.z])
            .collect();
        publish(&values) + 1
    })
}

/// Advance the bed by `step` s in terrain steps (at most 2^20). False, with
/// the bed of the last completed terrain step, on failure.
#[no_mangle]
pub extern "C" fn granular_omp_advance(step: f64) -> bool {
    BED.with_borrow_mut(|b| b.as_mut().is_some_and(|b| b.advance(step).is_ok()))
}

/// Number of bodies (container, particles, proxies), or 0 without a bed.
#[no_mangle]
pub extern "C" fn granular_omp_bodies() -> usize {
    BED.with_borrow(|b| {
        b.as_ref()
            .and_then(|b| b.system())
            .map_or(0, |s| s.bodies().len())
    })
}

/// Into DATA: time (s), number of particles, contacts of the last step,
/// kinetic energy (J), highest particle center (m), initial height (m),
/// packing density and depth (m). Returns the count (8), or 0 without a bed.
#[no_mangle]
pub extern "C" fn granular_omp_summary() -> usize {
    BED.with_borrow(|b| {
        let Some(b) = b.as_ref() else { return 0 };
        let (Some(sys), Some(ke), Some(z), Some((eta, depth))) = (
            b.system(),
            b.kinetic_energy(),
            b.current_height(),
            b.packing_density(),
        ) else {
            return 0;
        };
        publish(&[
            sys.time(),
            b.num_particles() as f64,
            sys.contacts().len() as f64,
            ke,
            z,
            b.init_height(),
            eta,
            depth,
        ])
    })
}

/// Into DATA, body `i`: tag, position (m), rotation (w, x, y, z), velocity
/// (m/s), angular velocity in the body frame (rad/s), then the contact force
/// (N, absolute frame) and torque (N m, body frame) of the last step.
/// Returns the count (20), or 0 for no such body.
#[no_mangle]
pub extern "C" fn granular_omp_body(i: usize) -> usize {
    BED.with_borrow(|b| {
        let Some(b) = b.as_ref() else { return 0 };
        let (Some(sys), Some(tag)) = (b.system(), b.tag(i)) else {
            return 0;
        };
        let Some(body) = sys.bodies().get(i) else {
            return 0;
        };
        let (p, q, v, w) = (
            body.position(),
            body.rotation(),
            body.velocity(),
            body.angular_velocity_local(),
        );
        let (f, t) = sys.contact_load(i);
        publish(&[
            f64::from(tag),
            p.x,
            p.y,
            p.z,
            q.w,
            q.x,
            q.y,
            q.z,
            v.x,
            v.y,
            v.z,
            w.x,
            w.y,
            w.z,
            f.x,
            f.y,
            f.z,
            t.x,
            t.y,
            t.z,
        ])
    })
}

/// Build a DEM bed from the GRANULAR_DEM specification text in INPUT (at
/// most 64 KiB; a NUL and the text of a checkpoint may follow), with DEM step `step_size` (s) and settling time
/// `settling_time` (s); `compiled_quirks` reproduces the compiled reader.
/// The bed is constructed at once (at most 16,000 particles). False, with
/// the previous bed kept, for an invalid text or value.
#[no_mangle]
pub extern "C" fn granular_dem_open(
    step_size: f64,
    settling_time: f64,
    compiled_quirks: bool,
) -> bool {
    let Some(mut bed) = INPUT.with_borrow(|b| {
        let (spec, checkpoint) = spec_and_checkpoint(b)?;
        let mut bed = GranularDemTerrain::from_json(spec, compiled_quirks).ok()?;
        checkpoint
            .is_none_or(|c| bed.set_checkpoint(c))
            .then_some(bed)
    }) else {
        return false;
    };
    bed.step_size = step_size;
    bed.settling_time = settling_time;
    if bed.construct().is_err() {
        return false;
    }
    DEM_BED.with(|s| s.replace(Some(bed)));
    true
}

/// `Settle` of the DEM bed: the number of steps taken, or -1 with the bed
/// unchanged (no bed, more than 2^20 steps, a failed step).
#[no_mangle]
pub extern "C" fn granular_dem_settle() -> i32 {
    DEM_BED.with_borrow_mut(|b| match b.as_mut().map(GranularDemTerrain::settle) {
        Some(Ok(s)) => i32::try_from(s.steps).unwrap_or(-1),
        _ => -1,
    })
}

/// The checkpoint of the DEM bed into INPUT. Returns the length plus one, or
/// 0 without a bed.
#[no_mangle]
pub extern "C" fn granular_dem_checkpoint() -> usize {
    put_text(DEM_BED.with_borrow(|b| b.as_ref()?.write_checkpoint()))
}

/// Advance the DEM bed by `step` s in DEM steps (at most 2^20). False on
/// failure, with the bed of the last completed step.
#[no_mangle]
pub extern "C" fn granular_dem_advance(step: f64) -> bool {
    DEM_BED.with_borrow_mut(|b| b.as_mut().is_some_and(|b| b.advance(step).is_ok()))
}

/// Into DATA: time (s), number of particles, contacts of the last step,
/// kinetic energy (J), highest particle center (m), initial height (m),
/// packing density, depth (m), friction mode (0 frictionless, 1 single
/// step, 2 multi-step), the `float` inflated radius, separation and domain
/// height (m), then Kn, Gn, Kt, Gt and the friction of grain contacts.
/// Returns the count (17), or 0 without a bed.
#[no_mangle]
pub extern "C" fn granular_dem_summary() -> usize {
    DEM_BED.with_borrow(|b| {
        let Some(b) = b.as_ref() else { return 0 };
        let (Some(dem), Some(ke), Some(z), Some((eta, depth))) = (
            b.dem(),
            b.kinetic_energy(),
            b.current_height(),
            b.packing_density(),
        ) else {
            return 0;
        };
        let mode = match b.tangential {
            DemFriction::Frictionless => 0.,
            DemFriction::SingleStep => 1.,
            DemFriction::MultiStep => 2.,
        };
        let [r, delta, dim_z] = b.construct_lengths();
        let mut v = vec![
            dem.time(),
            b.num_particles() as f64,
            dem.contact_count() as f64,
            ke,
            z,
            b.init_height(),
            eta,
            depth,
            mode,
            r,
            delta,
            dim_z,
        ];
        v.extend(b.grain_coefficients());
        publish(&v)
    })
}

/// Into DATA, particle `i` of the DEM bed: position (m), velocity (m/s) and
/// angular velocity (rad/s). Returns the count (9), or 0 for no such particle.
#[no_mangle]
pub extern "C" fn granular_dem_particle(i: usize) -> usize {
    DEM_BED.with_borrow(|b| {
        let Some(dem) = b.as_ref().and_then(|b| b.dem()) else {
            return 0;
        };
        let (Some(p), Some(w)) = (dem.particle(i), dem.angular_velocity(i)) else {
            return 0;
        };
        let (x, v) = (p.position, p.velocity);
        publish(&[x.x, x.y, x.z, v.x, v.y, v.z, w.x, w.y, w.z])
    })
}

/// Into DATA: Kn, Gn, Kt, Gt and friction of the mesh contacts of the DEM
/// bed with an object of the given SMC material (friction, restitution,
/// Young modulus (Pa), Poisson ratio, kn (N/m), gn (1/s), kt (N/m),
/// gt (1/s)). Returns the count (5), or 0 without a bed or for an invalid
/// material.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn granular_dem_mesh_coefficients(
    friction: f32,
    restitution: f32,
    young_modulus: f32,
    poisson_ratio: f32,
    kn: f32,
    gn: f32,
    kt: f32,
    gt: f32,
) -> usize {
    DEM_BED.with_borrow(|b| {
        let Some(b) = b.as_ref() else { return 0 };
        let mut m = ContactMaterialSmc::default();
        if !m.friction.set_friction(friction) {
            return 0;
        }
        m.friction.restitution = restitution;
        m.young_modulus = young_modulus;
        m.poisson_ratio = poisson_ratio;
        m.kn = kn;
        m.gn = gn;
        m.kt = kt;
        m.gt = gt;
        // mesh_coefficients refuses an invalid material.
        b.mesh_coefficients(&m).map_or(0, |c| publish(&c))
    })
}
